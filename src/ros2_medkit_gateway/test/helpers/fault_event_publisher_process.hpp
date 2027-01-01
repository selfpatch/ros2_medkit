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

#include <fcntl.h>
#include <medkit_test/wait_until.hpp>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

extern char ** environ;

namespace ros2_medkit_gateway::test_helpers {

/// RAII wrapper around `test_fault_event_publisher_helper`, spawned via
/// `posix_spawn()` (safe in multithreaded DDS test processes under TSan/ASan).
class FaultEventPublisherProcess {
 public:
  FaultEventPublisherProcess(const std::string & bin_path, const std::string & events_topic,
                             const std::string & history_topic = "",
                             std::chrono::milliseconds ready_timeout = std::chrono::milliseconds{10000}) {
    // Use AF_UNIX SOCK_STREAM | SOCK_CLOEXEC for child stdin so writes can pass
    // MSG_NOSIGNAL (no SIGPIPE crash if the child exits early, and no process-wide
    // signal state mutation under TSan), and pipe2(..., O_CLOEXEC) for stdout.
    int stdin_pair[2] = {-1, -1};
    int stdout_pipe[2] = {-1, -1};
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, stdin_pair) != 0) {
      throw std::runtime_error(std::string("socketpair(stdin) failed: ") + std::strerror(errno));
    }
    if (pipe2(stdout_pipe, O_CLOEXEC) != 0) {
      close(stdin_pair[0]);
      close(stdin_pair[1]);
      throw std::runtime_error(std::string("pipe2(stdout) failed: ") + std::strerror(errno));
    }

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, stdin_pair[0], STDIN_FILENO);
    posix_spawn_file_actions_adddup2(&actions, stdout_pipe[1], STDOUT_FILENO);
    posix_spawn_file_actions_addclose(&actions, stdin_pair[0]);
    posix_spawn_file_actions_addclose(&actions, stdin_pair[1]);
    posix_spawn_file_actions_addclose(&actions, stdout_pipe[0]);
    posix_spawn_file_actions_addclose(&actions, stdout_pipe[1]);

    std::vector<std::string> args = {bin_path};
    if (!events_topic.empty()) {
      args.emplace_back("--events-topic");
      args.push_back(events_topic);
    }
    if (!history_topic.empty()) {
      args.emplace_back("--history-topic");
      args.push_back(history_topic);
    }
    std::vector<char *> argv;
    argv.reserve(args.size() + 1);
    for (auto & arg : args) {
      argv.push_back(arg.data());
    }
    argv.push_back(nullptr);

    const int rc = posix_spawn(&pid_, bin_path.c_str(), &actions, nullptr, argv.data(), environ);
    posix_spawn_file_actions_destroy(&actions);
    close(stdin_pair[0]);
    close(stdout_pipe[1]);
    if (rc != 0) {
      close(stdin_pair[1]);
      close(stdout_pipe[0]);
      pid_ = -1;
      throw std::runtime_error(std::string("posix_spawn failed: ") + std::strerror(rc));
    }

    stdin_fd_ = stdin_pair[1];
    stdout_fd_ = stdout_pipe[0];

    std::string line;
    if (!read_line_until(line, std::chrono::steady_clock::now() + medkit_test::scaled(ready_timeout)) ||
        line != "READY") {
      stop();
      throw std::runtime_error("FaultEventPublisherProcess did not emit READY (got: '" + line + "')");
    }
  }

  ~FaultEventPublisherProcess() noexcept {
    stop();
  }

  FaultEventPublisherProcess(const FaultEventPublisherProcess &) = delete;
  FaultEventPublisherProcess & operator=(const FaultEventPublisherProcess &) = delete;
  FaultEventPublisherProcess(FaultEventPublisherProcess &&) = delete;
  FaultEventPublisherProcess & operator=(FaultEventPublisherProcess &&) = delete;

  pid_t pid() const noexcept {
    return pid_;
  }

  bool publish(const std::string & code, const std::string & source, const std::string & owner = "*",
               int32_t timestamp_sec = 0, std::chrono::milliseconds timeout = std::chrono::milliseconds{5000}) {
    const uint64_t seq = next_seq_++;
    std::ostringstream oss;
    oss << "PUBLISH " << seq << ' ' << code << ' ' << source << ' ' << owner << ' ' << timestamp_sec << '\n';
    if (!write_all(oss.str())) {
      return false;
    }
    std::string tag;
    std::istringstream rest;
    if (!read_reply_for_seq(seq, tag, rest, timeout)) {
      return false;
    }
    std::string reply_code;
    return tag == "PUBLISHED" && (rest >> reply_code) && reply_code == code;
  }

  std::pair<size_t, size_t> subscription_counts(std::chrono::milliseconds timeout = std::chrono::milliseconds{2000}) {
    const uint64_t seq = next_seq_++;
    std::ostringstream oss;
    oss << "SUB_COUNTS " << seq << '\n';
    if (!write_all(oss.str())) {
      return {0u, 0u};
    }
    std::string tag;
    std::istringstream rest;
    if (!read_reply_for_seq(seq, tag, rest, timeout)) {
      return {0u, 0u};
    }
    size_t events_count = 0u;
    size_t history_count = 0u;
    if (tag == "SUB_COUNTS" && (rest >> events_count >> history_count)) {
      return {events_count, history_count};
    }
    return {0u, 0u};
  }

  void stop() noexcept {
    try {
      if (stdin_fd_ >= 0) {
        // Closing the socket delivers EOF to the helper's getline loop without
        // writing to a potentially broken peer.
        close(stdin_fd_);
        stdin_fd_ = -1;
      }
      if (stdout_fd_ >= 0) {
        close(stdout_fd_);
        stdout_fd_ = -1;
      }
      if (pid_ > 0) {
        // Resume if a test left the helper SIGSTOPped so it can observe EOF and exit cleanly.
        kill(pid_, SIGCONT);
        int status = 0;
        auto reaped = [&]() {
          const pid_t w = waitpid(pid_, &status, WNOHANG);
          return w == pid_ || (w < 0 && errno == ECHILD);
        };
        if (!medkit_test::wait_until(reaped, std::chrono::milliseconds{3000})) {
          kill(pid_, SIGTERM);
          if (!medkit_test::wait_until(reaped, std::chrono::milliseconds{2000})) {
            kill(pid_, SIGKILL);
            while (waitpid(pid_, &status, 0) < 0 && errno == EINTR) {
            }
          }
        }
        pid_ = -1;
      }
    } catch (...) {
      if (pid_ > 0) {
        kill(pid_, SIGKILL);
        int status = 0;
        while (waitpid(pid_, &status, 0) < 0 && errno == EINTR) {
        }
        pid_ = -1;
      }
    }
  }

 private:
  bool write_all(const std::string & data) {
    if (stdin_fd_ < 0) {
      return false;
    }
    size_t written = 0;
    while (written < data.size()) {
      const ssize_t n = send(stdin_fd_, data.data() + written, data.size() - written, MSG_NOSIGNAL);
      if (n < 0) {
        if (errno == EINTR) {
          continue;
        }
        return false;
      }
      written += static_cast<size_t>(n);
    }
    return true;
  }

  bool read_reply_for_seq(uint64_t expected_seq, std::string & tag_out, std::istringstream & rest_out,
                          std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + medkit_test::scaled(timeout);
    std::string line;
    while (read_line_until(line, deadline)) {
      std::istringstream iss(line);
      std::string tag;
      uint64_t reply_seq = 0u;
      if (!(iss >> tag >> reply_seq)) {
        continue;
      }
      // Discard late replies from earlier timed-out requests so subsequent
      // requests stay synchronized.
      if (reply_seq < expected_seq) {
        continue;
      }
      if (reply_seq != expected_seq) {
        return false;
      }
      tag_out = std::move(tag);
      rest_out = std::move(iss);
      return true;
    }
    return false;
  }

  bool read_line_until(std::string & out, std::chrono::steady_clock::time_point deadline) {
    out.clear();
    while (true) {
      const auto nl = read_buffer_.find('\n');
      if (nl != std::string::npos) {
        out = read_buffer_.substr(0, nl);
        read_buffer_.erase(0, nl + 1);
        return true;
      }
      if (stdout_fd_ < 0) {
        return false;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
      pollfd pfd{};
      pfd.fd = stdout_fd_;
      pfd.events = POLLIN;
      const int ready = poll(&pfd, 1, static_cast<int>(std::max<int64_t>(1, remaining_ms)));
      if (ready < 0) {
        if (errno == EINTR) {
          continue;
        }
        return false;
      }
      if (ready == 0) {
        continue;
      }
      char chunk[256];
      const ssize_t n = read(stdout_fd_, chunk, sizeof(chunk));
      if (n <= 0) {
        if (n < 0 && errno == EINTR) {
          continue;
        }
        return false;
      }
      read_buffer_.append(chunk, static_cast<size_t>(n));
    }
  }

  pid_t pid_{-1};
  int stdin_fd_{-1};
  int stdout_fd_{-1};
  uint64_t next_seq_{1u};
  std::string read_buffer_;
};

}  // namespace ros2_medkit_gateway::test_helpers
