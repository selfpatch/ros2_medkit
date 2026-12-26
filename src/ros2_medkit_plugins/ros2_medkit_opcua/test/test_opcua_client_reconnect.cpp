// Copyright 2026 mfaferek93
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

// OpcuaClient across a link that goes away and comes back, against the real
// test_alarm_server behind a TCP proxy the test can blackhole or cut. The
// server keeps the session alive the whole time, which is what a PLC behind a
// flapping switch port does and what open62541 then tries to re-activate.

#include "ros2_medkit_opcua/node_map.hpp"
#include "ros2_medkit_opcua/opcua_client.hpp"
#include "ros2_medkit_opcua/opcua_poller.hpp"

#include "link_proxy.hpp"
#include "medkit_test/wait_until.hpp"

#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace ros2_medkit_gateway {
namespace {

using namespace std::chrono_literals;
using test_support::LinkProxy;
using test_support::listen_loopback;

uint16_t free_port() {
  uint16_t port = 0;
  int fd = listen_loopback(&port);
  ::close(fd);
  return port;
}

/// test_alarm_server as a child process, driven over its stdin. Its stdout,
/// command replies and open62541's log both, is drained for the child's whole
/// life so a full pipe can never stall the server.
class AlarmServer {
 public:
  bool start(const std::string & binary, const std::vector<std::string> & extra_args = {}) {
    for (int attempt = 0; attempt < 3; ++attempt) {
      port_ = free_port();
      int in[2];
      int out[2];
      if (::pipe(in) != 0) {
        return false;
      }
      if (::pipe(out) != 0) {
        ::close(in[0]);
        ::close(in[1]);
        return false;
      }
      ::fcntl(in[1], F_SETFD, FD_CLOEXEC);
      ::fcntl(out[0], F_SETFD, FD_CLOEXEC);
      pid_ = ::fork();
      if (pid_ == 0) {
        ::dup2(in[0], STDIN_FILENO);
        ::dup2(out[1], STDOUT_FILENO);
        const std::string port = std::to_string(port_);
        std::vector<char *> argv{const_cast<char *>(binary.c_str()), const_cast<char *>("--port"),
                                 const_cast<char *>(port.c_str())};
        for (const auto & arg : extra_args) {
          argv.push_back(const_cast<char *>(arg.c_str()));
        }
        argv.push_back(nullptr);
        ::execv(binary.c_str(), argv.data());
        ::_exit(127);
      }
      ::close(in[0]);
      ::close(out[1]);
      stdin_ = ::fdopen(in[1], "w");
      stdout_fd_ = out[0];
      {
        std::lock_guard<std::mutex> lock(output_mutex_);
        output_.clear();
        output_closed_ = false;
      }
      reader_ = std::thread([this] {
        drain();
      });
      if (wait_for_line("READY", 15s)) {
        return true;
      }
      stop();
    }
    return false;
  }

  void command(const std::string & line) {
    std::fprintf(stdin_, "%s\n", line.c_str());
    std::fflush(stdin_);
  }

  uint16_t port() const {
    return port_;
  }

  uint16_t namespace_index() const {
    return namespace_index_;
  }

  void stop() {
    if (stdin_ != nullptr) {
      std::fclose(stdin_);
      stdin_ = nullptr;
    }
    if (pid_ > 0) {
      ::kill(pid_, SIGTERM);
      if (!reap(5s)) {
        ::kill(pid_, SIGKILL);
        ::waitpid(pid_, nullptr, 0);
      }
      pid_ = -1;
    }
    if (reader_.joinable()) {
      reader_.join();
    }
    if (stdout_fd_ >= 0) {
      ::close(stdout_fd_);
      stdout_fd_ = -1;
    }
  }

  ~AlarmServer() {
    stop();
  }

  // Owns a child process, its pipes and the thread draining them.
  AlarmServer() = default;
  AlarmServer(const AlarmServer &) = delete;
  AlarmServer & operator=(const AlarmServer &) = delete;
  AlarmServer(AlarmServer &&) = delete;
  AlarmServer & operator=(AlarmServer &&) = delete;

 private:
  bool reap(std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (::waitpid(pid_, nullptr, WNOHANG) == pid_) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  // Runs until the child closes its stdout, which it does when it exits.
  void drain() {
    char chunk[4096];
    for (;;) {
      ssize_t n = ::read(stdout_fd_, chunk, sizeof(chunk));
      if (n < 0 && errno == EINTR) {
        continue;
      }
      std::lock_guard<std::mutex> lock(output_mutex_);
      if (n <= 0) {
        output_closed_ = true;
        output_cv_.notify_all();
        return;
      }
      // Only the start-up banner is ever looked up; keep the head, drop the rest.
      if (output_.size() < 64 * 1024) {
        output_.append(chunk, static_cast<size_t>(n));
      }
      output_cv_.notify_all();
    }
  }

  bool wait_for_line(const std::string & prefix, std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(output_mutex_);
    size_t at = std::string::npos;
    const bool found = output_cv_.wait_for(lock, timeout, [&] {
      at = output_.find(prefix);
      return (at != std::string::npos && output_.find('\n', at) != std::string::npos) || output_closed_;
    });
    if (!found || at == std::string::npos) {
      return false;
    }
    const auto ns_at = output_.find("namespace=", at);
    if (ns_at != std::string::npos) {
      namespace_index_ = static_cast<uint16_t>(std::stoi(output_.substr(ns_at + 10)));
    }
    return true;
  }

  pid_t pid_{-1};
  uint16_t port_{0};
  uint16_t namespace_index_{0};
  FILE * stdin_{nullptr};
  int stdout_fd_{-1};
  std::thread reader_;
  std::mutex output_mutex_;
  std::condition_variable output_cv_;
  std::string output_;
  bool output_closed_{false};
};

const opcua::NodeId kServerObject(0, UA_NS0ID_SERVER);
const opcua::NodeId kServerCurrentTime(0, UA_NS0ID_SERVER_SERVERSTATUS_CURRENTTIME);

class OpcuaClientReconnect : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(server_.start(TEST_ALARM_SERVER_BIN)) << "test_alarm_server did not start";
    ASSERT_TRUE(proxy_.start(server_.port()));
    config_.endpoint_url = "opc.tcp://127.0.0.1:" + std::to_string(proxy_.port());
    config_.connect_timeout = 1000ms;
    ASSERT_TRUE(client_.connect(config_));
  }

  /// Event subscription on the Server object, counting into ``counter``.
  void subscribe(std::atomic<int> & counter) {
    const uint32_t sub = client_.create_subscription(50.0, [](const std::string &, const OpcuaValue &) {});
    ASSERT_NE(sub, 0u);
    ASSERT_NE(add_counting_item(sub, kServerObject, counter), 0u);
  }

  /// Event item counting into ``counter``. The callback also holds ``held``,
  /// so a test can see when the client lets go of it.
  uint32_t add_counting_item(uint32_t sub, const opcua::NodeId & source, std::atomic<int> & counter,
                             std::shared_ptr<int> held = nullptr) {
    return client_.add_event_monitored_item(
        sub, source, {}, [&counter, held = std::move(held)](const auto &, const auto &, const auto &, const auto &) {
          counter.fetch_add(1);
        });
  }

  bool pump_until(const std::function<bool()> & done, std::chrono::milliseconds timeout = 5s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      client_.run_iterate(20);
      if (done()) {
        return true;
      }
    }
    return done();
  }

  /// Fires one server event and waits until ``counter`` moves past ``before``.
  bool fire_and_wait(std::atomic<int> & counter) {
    const int before = counter.load();
    server_.command("sysevent");
    return pump_until([&] {
      return counter.load() > before;
    });
  }

  // Members, not test locals: an item still held at the end of a test can
  // deliver while the client is torn down.
  std::atomic<int> old_events{0};
  std::atomic<int> new_events{0};
  std::atomic<int> round_events[6]{};
  std::atomic<int> old_changes{0};
  std::atomic<int> new_changes{0};
  std::mutex changed_values_mutex_;
  std::map<std::string, OpcuaValue> changed_values_;

  AlarmServer server_;
  LinkProxy proxy_;
  OpcuaClientConfig config_;
  OpcuaClient client_;
};

// A read that times out on a blackholed link marks the client disconnected.
// The reconnect rebuilds the client while open62541 still holds the old
// session and its subscriptions; nothing of them may be touched after it
// freed them, and the old event item must not deliver on the new session.
TEST_F(OpcuaClientReconnect, BlackholedReadThenReconnect) {
  subscribe(old_events);
  ASSERT_TRUE(fire_and_wait(old_events));

  proxy_.set_mode(LinkProxy::Mode::Blackhole);
  EXPECT_FALSE(client_.read_value(kServerCurrentTime).good);
  ASSERT_FALSE(client_.is_connected());
  proxy_.set_mode(LinkProxy::Mode::Up);
  proxy_.cut();

  ASSERT_TRUE(client_.connect(config_));
  subscribe(new_events);
  const int old_before = old_events.load();
  ASSERT_TRUE(fire_and_wait(new_events));
  // A second round so a late delivery to the old item has had its chance.
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_events.load(), old_before);
}

// A value whose own status is BadNotConnected (a gateway server reporting a
// tag whose device is offline) is not a lost link: the read fails, but the
// session, its event item and every other value stay up.
TEST_F(OpcuaClientReconnect, NotConnectedValueKeepsSession) {
  subscribe(old_events);
  ASSERT_TRUE(fire_and_wait(old_events));

  server_.command("notconnected StatusWord");
  const opcua::NodeId status_word(server_.namespace_index(), "StatusWord");
  ASSERT_TRUE(pump_until([&] {
    return !client_.read_value(status_word).good;
  }));
  EXPECT_TRUE(client_.is_connected());
  EXPECT_TRUE(client_.read_value(opcua::NodeId(server_.namespace_index(), "Tank.Level")).good);
  ASSERT_TRUE(fire_and_wait(old_events));
  EXPECT_TRUE(client_.is_connected());
}

// Byte and SByte read as numbers on all three read paths, so a threshold or a
// status bit on an 8-bit register is evaluated. 200 has the top bit set: a
// sign-extended Byte would read -56.
TEST_F(OpcuaClientReconnect, EightBitIntegersReadAsNumbers) {
  const opcua::NodeId status_byte(server_.namespace_index(), "StatusByte");
  const opcua::NodeId offset_sbyte(server_.namespace_index(), "OffsetSByte");
  const OpcuaValue status{int32_t{200}};
  const OpcuaValue offset{int32_t{-100}};

  const auto single = client_.read_value(status_byte);
  EXPECT_TRUE(single.good);
  EXPECT_EQ(single.value, status);

  const auto batch = client_.read_values({status_byte, offset_sbyte});
  ASSERT_EQ(batch.size(), 2u);
  EXPECT_TRUE(batch[0].good);
  EXPECT_EQ(batch[0].value, status);
  EXPECT_TRUE(batch[1].good);
  EXPECT_EQ(batch[1].value, offset);

  const uint32_t sub = client_.create_subscription(50.0, [this](const std::string & node_id, const OpcuaValue & value) {
    std::lock_guard<std::mutex> lock(changed_values_mutex_);
    changed_values_[node_id] = value;
  });
  ASSERT_NE(sub, 0u);
  ASSERT_TRUE(client_.add_monitored_item(sub, status_byte));
  ASSERT_TRUE(client_.add_monitored_item(sub, offset_sbyte));
  ASSERT_TRUE(pump_until([&] {
    std::lock_guard<std::mutex> lock(changed_values_mutex_);
    return changed_values_.size() == 2;
  }));
  std::lock_guard<std::mutex> lock(changed_values_mutex_);
  EXPECT_EQ(changed_values_[status_byte.toString()], status);
  EXPECT_EQ(changed_values_[offset_sbyte.toString()], offset);
}

#if !MEDKIT_OPCUA_READ_ONLY
// A write that names the session its NodeId was resolved on is refused on the
// next session, and the value on the server stays what it was.
TEST_F(OpcuaClientReconnect, WriteNamedForAnEarlierSessionIsRefused) {
  const opcua::NodeId status_word(server_.namespace_index(), "StatusWord");
  auto value_on_server = [&]() -> int64_t {
    const auto read = client_.read_value(status_word);
    EXPECT_TRUE(read.good);
    return std::visit(
        [](auto && v) -> int64_t {
          if constexpr (std::is_arithmetic_v<std::decay_t<decltype(v)>>) {
            return static_cast<int64_t>(v);
          }
          return -1;
        },
        read.value);
  };
  const uint64_t first = client_.connection_generation();
  ASSERT_TRUE(client_.write_value(status_word, OpcuaValue{int32_t{5}}, "int", first));
  ASSERT_EQ(value_on_server(), 5);

  proxy_.cut();
  EXPECT_FALSE(client_.read_value(kServerCurrentTime).good);
  ASSERT_TRUE(client_.connect(config_));
  ASSERT_NE(client_.connection_generation(), first);

  const auto refused = client_.write_value(status_word, OpcuaValue{int32_t{9}}, "int", first);
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error().code, OpcuaClient::WriteError::NodeNotResolved);
  EXPECT_EQ(value_on_server(), 5);

  EXPECT_TRUE(client_.write_value(status_word, OpcuaValue{int32_t{9}}, "int", client_.connection_generation()));
  EXPECT_EQ(value_on_server(), 9);
  // A write that names no session is a plain node_id entry: not checked.
  EXPECT_TRUE(client_.write_value(status_word, OpcuaValue{int32_t{7}}, "int"));
  EXPECT_EQ(value_on_server(), 7);
}

// The hint "float" stands for Float and Double, and a Double node refuses a Float.
TEST_F(OpcuaClientReconnect, WriteReachesADoubleNode) {
  const opcua::NodeId setpoint(server_.namespace_index(), "Tank.Setpoint");
  const auto written = client_.write_value(setpoint, OpcuaValue{0.1}, "float");
  ASSERT_TRUE(written.has_value()) << written.error().message;
  EXPECT_EQ(client_.read_value(setpoint).value, OpcuaValue{0.1});
}

TEST_F(OpcuaClientReconnect, WriteRefusesANumberAFloatCannotHold) {
  const opcua::NodeId pressure(server_.namespace_index(), "Tank.Pressure");
  ASSERT_TRUE(client_.write_value(pressure, OpcuaValue{0.5}, "float"));
  // With the hint, and without one, where the type comes from the value on the server.
  for (const char * hint : {"float", ""}) {
    const auto refused = client_.write_value(pressure, OpcuaValue{1e300}, hint);
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error().code, OpcuaClient::WriteError::TypeMismatch);
  }
  EXPECT_EQ(client_.read_value(pressure).value, OpcuaValue{0.5F});
}
#endif  // !MEDKIT_OPCUA_READ_ONLY

// Same, with the read failing on a link that was cut instead.
TEST_F(OpcuaClientReconnect, CutLinkReadThenReconnect) {
  subscribe(old_events);
  ASSERT_TRUE(fire_and_wait(old_events));

  proxy_.cut();
  EXPECT_FALSE(client_.read_value(kServerCurrentTime).good);
  ASSERT_FALSE(client_.is_connected());

  ASSERT_TRUE(client_.connect(config_));
  subscribe(new_events);
  const int old_before = old_events.load();
  ASSERT_TRUE(fire_and_wait(new_events));
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_events.load(), old_before);
}

// The peer resets the connection between two requests and nothing calls
// run_iterate, as in poll mode. open62541 closes the socket on the failed send
// and returns BadConnectionClosed, but its channel still reads OPEN and its
// session ACTIVATED, so the code alone must mark the client down.
TEST_F(OpcuaClientReconnect, ResetLinkPollOnly) {
  ASSERT_TRUE(client_.read_value(kServerCurrentTime).good);
  proxy_.reset();
  int failed = 0;
  for (int i = 0; i < 5; ++i) {
    failed += client_.read_value(kServerCurrentTime).good ? 0 : 1;
  }
  EXPECT_EQ(failed, 5);
  EXPECT_FALSE(client_.is_connected());
}

// The event pump sees the cut first (run_iterate), the reconnect follows.
TEST_F(OpcuaClientReconnect, CutLinkSeenByIterateThenReconnect) {
  subscribe(old_events);
  ASSERT_TRUE(fire_and_wait(old_events));

  proxy_.cut();
  ASSERT_TRUE(pump_until([&] {
    return !client_.is_connected();
  }));

  ASSERT_TRUE(client_.connect(config_));
  subscribe(new_events);
  const int old_before = old_events.load();
  ASSERT_TRUE(fire_and_wait(new_events));
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_events.load(), old_before);
}

// Repeated flaps on one client, each followed by a reconnect and resubscribe,
// as the poller does on a link with a bad cable. Every item of an earlier
// round must stay silent while the current one delivers.
TEST_F(OpcuaClientReconnect, RepeatedFlaps) {
  constexpr int kRounds = 5;
  auto retired_unchanged = [&](int round, const std::vector<int> & before) {
    for (int r = 0; r < round; ++r) {
      EXPECT_EQ(round_events[r].load(), before[static_cast<size_t>(r)]) << "item of round " << r << " delivered";
    }
  };
  for (int round = 0; round <= kRounds; ++round) {
    auto & events = round_events[round];
    subscribe(events);
    std::vector<int> before;
    before.reserve(static_cast<size_t>(round));
    for (int r = 0; r < round; ++r) {
      before.push_back(round_events[r].load());
    }
    ASSERT_TRUE(fire_and_wait(events)) << "round " << round;
    // A second event so a late delivery to a retired item has had its chance.
    ASSERT_TRUE(fire_and_wait(events)) << "round " << round;
    retired_unchanged(round, before);
    if (round == kRounds) {
      break;
    }
    if (round % 2 == 0) {
      proxy_.set_mode(LinkProxy::Mode::Blackhole);
      EXPECT_FALSE(client_.read_value(kServerCurrentTime).good);
      proxy_.set_mode(LinkProxy::Mode::Up);
    }
    proxy_.cut();
    pump_until([&] {
      return !client_.is_connected();
    });
    ASSERT_FALSE(client_.is_connected()) << "round " << round;
    ASSERT_TRUE(client_.connect(config_)) << "round " << round;
  }
}

// Removing one live item of a subscription silences it and releases its
// callback right away, while its peer on the same subscription keeps
// delivering.
TEST_F(OpcuaClientReconnect, RemoveLiveItemKeepsPeer) {
  const uint32_t sub = client_.create_subscription(50.0, [](const std::string &, const OpcuaValue &) {});
  ASSERT_NE(sub, 0u);
  auto held = std::make_shared<int>(0);
  std::weak_ptr<int> watch = held;
  const uint32_t removed = add_counting_item(sub, kServerObject, old_events, std::move(held));
  ASSERT_NE(removed, 0u);
  ASSERT_NE(add_counting_item(sub, kServerObject, new_events), 0u);
  ASSERT_TRUE(fire_and_wait(old_events));
  ASSERT_TRUE(pump_until([&] {
    return new_events.load() > 0;
  }));

  ASSERT_TRUE(client_.remove_event_monitored_item(sub, removed));
  EXPECT_TRUE(watch.expired()) << "the removed item's callback is still held";
  EXPECT_FALSE(client_.remove_event_monitored_item(sub, removed)) << "removed twice";

  const int old_before = old_events.load();
  ASSERT_TRUE(fire_and_wait(new_events));
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_events.load(), old_before);
}

// An item the client cannot create returns 0 and lets go of its callback,
// whether the client refuses it before any request (unknown subscription) or
// the server rejects it (unknown event source). A valid item created next
// still delivers.
TEST_F(OpcuaClientReconnect, FailedItemCreationReleasesCallback) {
  const uint32_t sub = client_.create_subscription(50.0, [](const std::string &, const OpcuaValue &) {});
  ASSERT_NE(sub, 0u);

  auto unknown_sub = std::make_shared<int>(0);
  std::weak_ptr<int> unknown_sub_watch = unknown_sub;
  EXPECT_EQ(add_counting_item(sub + 1000, kServerObject, old_events, std::move(unknown_sub)), 0u);
  EXPECT_TRUE(unknown_sub_watch.expired()) << "callback of an item on an unknown subscription is still held";

  auto unknown_source = std::make_shared<int>(0);
  std::weak_ptr<int> unknown_source_watch = unknown_source;
  EXPECT_EQ(add_counting_item(sub, opcua::NodeId(0, 999999u), old_events, std::move(unknown_source)), 0u);
  EXPECT_TRUE(unknown_source_watch.expired()) << "callback of an item the server rejected is still held";

  ASSERT_NE(add_counting_item(sub, kServerObject, new_events), 0u);
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_events.load(), 0);
}

// Two subscriptions each get their own monitored item ids, so both of these
// items can carry the same id. Removing one must remove that one only.
TEST_F(OpcuaClientReconnect, SameItemIdInTwoSubscriptions) {
  const uint32_t sub_a = client_.create_subscription(50.0, [](const std::string &, const OpcuaValue &) {});
  const uint32_t sub_b = client_.create_subscription(50.0, [](const std::string &, const OpcuaValue &) {});
  ASSERT_NE(sub_a, 0u);
  ASSERT_NE(sub_b, 0u);
  const uint32_t item_a = add_counting_item(sub_a, kServerObject, old_events);
  const uint32_t item_b = add_counting_item(sub_b, kServerObject, new_events);
  ASSERT_NE(item_a, 0u);
  ASSERT_NE(item_b, 0u);
  ASSERT_TRUE(fire_and_wait(old_events));

  ASSERT_TRUE(client_.remove_event_monitored_item(sub_a, item_a));
  const int a_before = old_events.load();
  ASSERT_TRUE(fire_and_wait(new_events));
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_events.load(), a_before);
  EXPECT_TRUE(client_.remove_event_monitored_item(sub_b, item_b));
}

// Data-change items go the same way as event items: across a cut link and a
// reconnect, the old item stays silent and the one created on the new session
// delivers, next to an event item on the same subscription.
TEST_F(OpcuaClientReconnect, DataChangeItemAcrossReconnect) {
  const opcua::NodeId status_word(server_.namespace_index(), "StatusWord");
  auto data_item = [&](std::atomic<int> & changes, std::atomic<int> & events) {
    const uint32_t sub = client_.create_subscription(50.0, [&changes](const std::string &, const OpcuaValue &) {
      changes.fetch_add(1);
    });
    ASSERT_NE(sub, 0u);
    ASSERT_TRUE(client_.add_monitored_item(sub, status_word));
    ASSERT_NE(add_counting_item(sub, kServerObject, events), 0u);
  };
  auto change_and_wait = [&](std::atomic<int> & changes, int value) {
    const int before = changes.load();
    server_.command("set StatusWord " + std::to_string(value));
    return pump_until([&] {
      return changes.load() > before;
    });
  };

  data_item(old_changes, old_events);
  ASSERT_TRUE(change_and_wait(old_changes, 1));
  ASSERT_TRUE(fire_and_wait(old_events));

  proxy_.cut();
  ASSERT_TRUE(pump_until([&] {
    return !client_.is_connected();
  }));
  ASSERT_TRUE(client_.connect(config_));

  data_item(new_changes, new_events);
  const int old_changes_before = old_changes.load();
  const int old_events_before = old_events.load();
  ASSERT_TRUE(change_and_wait(new_changes, 2));
  ASSERT_TRUE(change_and_wait(new_changes, 3));
  ASSERT_TRUE(fire_and_wait(new_events));
  EXPECT_EQ(old_changes.load(), old_changes_before);
  EXPECT_EQ(old_events.load(), old_events_before);
}

// Issue #768: a server that freezes with its TCP socket still open sends no
// RST/FIN, so run_iterate() sees neither a socket error nor a session drop.
// With connectivity_check_interval enabled, the background connectivity read
// times out, marks the client disconnected with BadTimeout, and lets the
// subsequent reconnect rebuild working subscriptions.
TEST_F(OpcuaClientReconnect, BlackholedSubscriptionIterateDisconnectsAndReconnects) {
  config_.connectivity_check_interval = 200ms;
  client_.set_connectivity_check_interval(config_.connectivity_check_interval);

  const opcua::NodeId status_word(server_.namespace_index(), "StatusWord");
  auto subscribe_data = [&](std::atomic<int> & changes) {
    const uint32_t sub = client_.create_subscription(50.0, [&changes](const std::string &, const OpcuaValue &) {
      changes.fetch_add(1);
    });
    ASSERT_NE(sub, 0u);
    ASSERT_TRUE(client_.add_monitored_item(sub, status_word));
  };

  subscribe_data(old_changes);
  server_.command("set StatusWord 1");
  ASSERT_TRUE(pump_until([&] {
    return old_changes.load() > 0;
  }));

  proxy_.set_mode(LinkProxy::Mode::Blackhole);
  ASSERT_TRUE(pump_until(
      [&] {
        return !client_.is_connected();
      },
      5s));
  EXPECT_EQ(client_.last_error(), "BadTimeout");

  proxy_.set_mode(LinkProxy::Mode::Up);
  proxy_.cut();
  ASSERT_TRUE(client_.connect(config_));

  subscribe_data(new_changes);
  const int old_before = old_changes.load();
  const int new_before = new_changes.load();
  server_.command("set StatusWord 2");
  ASSERT_TRUE(pump_until([&] {
    return new_changes.load() > new_before;
  }));
  EXPECT_EQ(old_changes.load(), old_before);
}

// Connectivity checks against a healthy server must not trigger false
// disconnects even after running past connect_timeout.
TEST_F(OpcuaClientReconnect, HealthySubscriptionWithConnectivityCheckStaysConnected) {
  config_.connectivity_check_interval = 150ms;
  client_.set_connectivity_check_interval(config_.connectivity_check_interval);

  const opcua::NodeId status_word(server_.namespace_index(), "StatusWord");
  const uint32_t sub = client_.create_subscription(50.0, [this](const std::string &, const OpcuaValue &) {
    old_changes.fetch_add(1);
  });
  ASSERT_NE(sub, 0u);
  ASSERT_TRUE(client_.add_monitored_item(sub, status_word));

  const auto deadline = std::chrono::steady_clock::now() + 1500ms;
  while (std::chrono::steady_clock::now() < deadline) {
    client_.run_iterate(50);
    ASSERT_TRUE(client_.is_connected());
  }
  EXPECT_EQ(client_.last_error(), "");
}

// Issue #768: verify OpcuaPoller enables connectivity checks only when
// data subscriptions or event alarms are active (off in pure poll mode).
TEST_F(OpcuaClientReconnect, PollerArmsConnectivityCheckOnlyWithSubscriptionsOrEventAlarms) {
  const auto yaml_path = std::filesystem::temp_directory_path() / "test_opcua_poller_connectivity_poll_only.yaml";
  std::ofstream(yaml_path) << "area_id: plc_systems\n"
                           << "component_id: test_plc\n"
                           << "nodes:\n"
                           << "  - node_id: \"ns=" << server_.namespace_index() << ";s=StatusWord\"\n"
                           << "    entity_id: plc_app\n"
                           << "    data_name: status_word\n"
                           << "    data_type: int\n";
  NodeMap poll_map;
  const bool loaded = poll_map.load(yaml_path.string());
  std::remove(yaml_path.string().c_str());
  ASSERT_TRUE(loaded);

  PollerConfig poll_cfg;
  poll_cfg.prefer_subscriptions = false;
  poll_cfg.poll_interval = 200ms;
  poll_cfg.connectivity_check_interval = 200ms;
  OpcuaPoller poll_only(client_, poll_map);
  poll_only.start(poll_cfg);
  EXPECT_FALSE(poll_only.using_subscriptions());
  EXPECT_EQ(client_.current_config().connectivity_check_interval, 0ms);
  poll_only.stop();

  ASSERT_TRUE(client_.is_connected());
  NodeMap event_map;
  event_map.mutable_auto_alarms().enabled = true;
  event_map.finalize_auto_alarms_overlay();

  std::atomic<int> comms_lost_raises{0};
  std::atomic<int> comms_lost_clears{0};
  PollerConfig event_cfg;
  event_cfg.prefer_subscriptions = false;
  event_cfg.poll_interval = 10000ms;
  event_cfg.reconnect_interval = 100ms;
  event_cfg.comms_lost_debounce = 0ms;
  event_cfg.connectivity_check_interval = 200ms;
  OpcuaPoller event_poller(client_, event_map);
  event_poller.set_alarm_callback([&](const std::string &, const ros2_medkit::fault_detection::FaultSignal & sig) {
    if (sig.fault_code == kCommsLostFaultCode) {
      (sig.active ? comms_lost_raises : comms_lost_clears).fetch_add(1);
    }
  });
  event_poller.start(event_cfg);
  EXPECT_FALSE(event_poller.using_subscriptions());
  EXPECT_EQ(client_.current_config().connectivity_check_interval, 200ms);

  proxy_.set_mode(LinkProxy::Mode::Blackhole);
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return comms_lost_raises.load() >= 1 && !event_poller.snapshot().connected;
      },
      8s));

  proxy_.set_mode(LinkProxy::Mode::Up);
  proxy_.cut();
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return comms_lost_clears.load() >= 1 && client_.is_connected() &&
               client_.current_config().connectivity_check_interval == 200ms;
      },
      8s));
  event_poller.stop();
}

// Issue #768: in subscription mode with poll_interval >> connect_timeout,
// a blackholed link triggers PLC_COMMS_LOST, reconnects and clears it,
// re-arms connectivity_check_interval, and catches a second freeze.
TEST_F(OpcuaClientReconnect, PollerBlackholeRaisesCommsLostAndRearmsAfterReconnect) {
  const auto yaml_path = std::filesystem::temp_directory_path() / "test_opcua_poller_connectivity_sub.yaml";
  std::ofstream(yaml_path) << "area_id: plc_systems\n"
                           << "component_id: test_plc\n"
                           << "nodes:\n"
                           << "  - node_id: \"ns=" << server_.namespace_index() << ";s=StatusWord\"\n"
                           << "    entity_id: plc_app\n"
                           << "    data_name: status_word\n"
                           << "    data_type: int\n";
  NodeMap sub_map;
  const bool loaded = sub_map.load(yaml_path.string());
  std::remove(yaml_path.string().c_str());
  ASSERT_TRUE(loaded);

  std::atomic<int> comms_lost_raises{0};
  std::atomic<int> comms_lost_clears{0};
  PollerConfig cfg;
  cfg.prefer_subscriptions = true;
  cfg.subscription_interval_ms = 50.0;
  cfg.poll_interval = 10000ms;
  cfg.reconnect_interval = 100ms;
  cfg.comms_lost_debounce = 0ms;
  cfg.connectivity_check_interval = 200ms;

  OpcuaPoller poller(client_, sub_map);
  poller.set_alarm_callback([&](const std::string &, const ros2_medkit::fault_detection::FaultSignal & sig) {
    if (sig.fault_code == kCommsLostFaultCode) {
      (sig.active ? comms_lost_raises : comms_lost_clears).fetch_add(1);
    }
  });
  poller.start(cfg);
  ASSERT_TRUE(poller.using_subscriptions());
  EXPECT_EQ(client_.current_config().connectivity_check_interval, 200ms);

  proxy_.set_mode(LinkProxy::Mode::Blackhole);
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return comms_lost_raises.load() >= 1 && !poller.snapshot().connected;
      },
      8s));

  proxy_.set_mode(LinkProxy::Mode::Up);
  proxy_.cut();
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return comms_lost_clears.load() >= 1 && client_.is_connected() && poller.using_subscriptions() &&
               client_.current_config().connectivity_check_interval == 200ms;
      },
      8s));

  const int raises_before = comms_lost_raises.load();
  proxy_.set_mode(LinkProxy::Mode::Blackhole);
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return comms_lost_raises.load() > raises_before && !poller.snapshot().connected;
      },
      8s));

  proxy_.set_mode(LinkProxy::Mode::Up);
  proxy_.cut();
  poller.stop();
}

#ifdef UA_ENABLE_ENCRYPTION
// Overwrites the stack below the caller with a pattern, where the frames of the
// calls it returned from (connect among them) lived.
__attribute__((noinline)) void scribble_dead_stack() {
  volatile unsigned char junk[256 * 1024];
  for (auto & byte : junk) {
    byte = 0xA5;
  }
}

// A secured client behind the proxy: Basic256Sha256 SignAndEncrypt and a user
// login, against the fixture started with --secure and certificates made for
// this run.
class SecuredOpcuaClientReconnect : public ::testing::Test {
 protected:
  void SetUp() override {
    char dir_template[] = "/tmp/opcua_secured_reconnect_XXXXXX";
    ASSERT_NE(::mkdtemp(dir_template), nullptr);
    cert_dir_ = dir_template;
    const std::string gen = std::string("bash '") + GEN_TEST_CERTS_SH + "' '" + cert_dir_ + "' " + kServerUri + " " +
                            kClientUri + " >/dev/null";
    ASSERT_EQ(std::system(gen.c_str()), 0) << "gen_test_certs.sh failed";
    ASSERT_TRUE(
        server_.start(TEST_ALARM_SERVER_BIN, {"--secure", "--cert", cert_dir_ + "/server_cert.der", "--key",
                                              cert_dir_ + "/server_key.pem", "--trust", cert_dir_ + "/client_cert.der",
                                              "--app-uri", kServerUri, "--username", "medkit", "--password", "secret"}))
        << "secured test_alarm_server did not start";
    ASSERT_TRUE(proxy_.start(server_.port()));
    config_.endpoint_url = "opc.tcp://127.0.0.1:" + std::to_string(proxy_.port());
    config_.connect_timeout = 2000ms;
    config_.security_policy = SecurityPolicy::Basic256Sha256;
    config_.security_mode = SecurityMode::SignAndEncrypt;
    config_.client_cert_path = cert_dir_ + "/client_cert.der";
    config_.client_key_path = cert_dir_ + "/client_key.pem";
    config_.application_uri = kClientUri;
    config_.trust_list_paths = {cert_dir_ + "/server_cert.der"};
    config_.user_auth_mode = UserAuthMode::UsernamePassword;
    config_.username = "medkit";
    config_.password = "secret";
  }

  void TearDown() override {
    if (!cert_dir_.empty()) {
      std::error_code ec;
      std::filesystem::remove_all(cert_dir_, ec);
    }
  }

  bool pump_until_down(std::chrono::milliseconds timeout = 5s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline && client_.is_connected()) {
      client_.run_iterate(20);
    }
    return !client_.is_connected();
  }

  static constexpr const char * kServerUri = "urn:test:alarms:server";
  static constexpr const char * kClientUri = "urn:selfpatch:medkit:opcua-client";

  std::string cert_dir_;
  AlarmServer server_;
  LinkProxy proxy_;
  OpcuaClientConfig config_;
  OpcuaClient client_;
};

// The security policies log when a secured channel closes, through a pointer to
// the logger of the config the client was built from. That config has to
// outlive the client: kept only for the connect call, the pointer led into a
// stack frame long gone, and the close after a dropped link crashed the
// gateway (SIGSEGV in UA_ChannelModule_Delete_Context).
TEST_F(SecuredOpcuaClientReconnect, ChannelClosesAfterConnectReturned) {
  ASSERT_TRUE(client_.connect(config_));
  ASSERT_TRUE(client_.read_value(kServerCurrentTime).good);
  scribble_dead_stack();

  proxy_.cut();
  ASSERT_TRUE(pump_until_down());

  ASSERT_TRUE(client_.connect(config_));
  ASSERT_TRUE(client_.read_value(kServerCurrentTime).good);
  scribble_dead_stack();
  client_.disconnect();
  EXPECT_FALSE(client_.is_connected());
}

// A key, certificate or trust-list entry that can be read but not used is the
// client's own configuration: the server is never contacted.
TEST_F(SecuredOpcuaClientReconnect, UnusableSecurityMaterialIsAConfigurationError) {
  auto write_file = [this](const std::string & name, const std::string & content) {
    const std::string path = cert_dir_ + "/" + name;
    std::FILE * f = std::fopen(path.c_str(), "wb");
    EXPECT_NE(f, nullptr);
    if (f != nullptr) {
      std::fwrite(content.data(), 1, content.size(), f);
      std::fclose(f);
    }
    return path;
  };
  const std::string garbage(512, '\x5a');
  auto expect_refused = [this](const OpcuaClientConfig & config, const char * what) {
    OpcuaClient client;
    EXPECT_FALSE(client.connect(config)) << what;
    EXPECT_FALSE(client.is_connected()) << what;
    EXPECT_EQ(client.last_error(), "BadConfigurationError") << what;
  };

  OpcuaClientConfig bad_key = config_;
  bad_key.client_key_path = write_file("garbage_key.pem", garbage);
  expect_refused(bad_key, "a key of random bytes");

  const std::string encrypt = "openssl rsa -in '" + cert_dir_ + "/client_key.pem' -aes256 -passout pass:secret -out '" +
                              cert_dir_ + "/locked_key.pem' 2>/dev/null";
  ASSERT_EQ(std::system(encrypt.c_str()), 0);
  OpcuaClientConfig locked_key = config_;
  locked_key.client_key_path = cert_dir_ + "/locked_key.pem";
  expect_refused(locked_key, "a passphrase-protected key");

  OpcuaClientConfig bad_cert = config_;
  bad_cert.client_cert_path = write_file("garbage_cert.der", garbage);
  expect_refused(bad_cert, "a certificate of random bytes");

  OpcuaClientConfig bad_trust = config_;
  bad_trust.trust_list_paths.push_back(write_file("garbage_trust.der", garbage));
  expect_refused(bad_trust, "a trust-list entry of random bytes");

  OpcuaClientConfig no_policy = config_;
  no_policy.security_policy = SecurityPolicy::Aes256Sha256RsaPss;
  expect_refused(no_policy, "a policy the bundled open62541 does not have");

  // The same settings with the real key and certificate do connect.
  EXPECT_TRUE(client_.connect(config_));
  EXPECT_EQ(client_.last_error(), "");
}
#endif  // UA_ENABLE_ENCRYPTION

}  // namespace
}  // namespace ros2_medkit_gateway
