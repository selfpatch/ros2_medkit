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

#include <gtest/gtest.h>
#include <httplib.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "null_gateway_services.hpp"
#include "reserve_local_port.hpp"
#include "ros2_medkit_gateway/core/http/rest_server.hpp"
#include "ros2_medkit_gateway/core/http/warning_codes.hpp"
#include "ros2_medkit_gateway/core/managers/subscription_manager.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/resource_sampler.hpp"
#include "ros2_medkit_gateway/core/subscription_transport.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"

namespace ros2_medkit_gateway {
namespace {

using namespace std::chrono_literals;
using nlohmann::json;

constexpr auto kHealthPath = "/api/v1/health";
constexpr auto kVersionPath = "/api/v1/version-info";
constexpr std::size_t kByteBudget = 4096;

class CascadeFaultPlugin final : public GatewayPlugin, public FaultProvider {
 public:
  explicit CascadeFaultPlugin(json acknowledgement) : acknowledgement_(std::move(acknowledgement)) {
  }

  std::string name() const override {
    return "cascade-test";
  }

  void configure(const json &) override {
  }

  tl::expected<dto::FaultListResult, FaultProviderErrorInfo> list_faults(const std::string &) override {
    return dto::FaultListResult{json::object()};
  }

  tl::expected<dto::FaultDetailResult, FaultProviderErrorInfo> get_fault(const std::string &,
                                                                         const std::string &) override {
    return dto::FaultDetailResult{json::object()};
  }

  tl::expected<dto::FaultClearResult, FaultProviderErrorInfo> clear_fault(const std::string &,
                                                                          const std::string &) override {
    return dto::FaultClearResult{acknowledgement_};
  }

 private:
  json acknowledgement_;
};

class AuditGatewayServices final : public test_support::NullGatewayServices, public TypeSchemaProvider {
 public:
  void add_fault_component(const std::string & id, json acknowledgement) {
    Component component;
    component.id = id;
    cache_.update_all({}, {component}, {}, {});
    auto plugin = std::make_unique<CascadeFaultPlugin>(std::move(acknowledgement));
    const auto name = plugin->name();
    plugins_.add_plugin(std::move(plugin));
    plugins_.register_entity_ownership(name, {{SovdEntityType::COMPONENT, id}});
  }
  PluginManager * plugin_manager() override {
    return &plugins_;
  }
  SubscriptionManager * subscription_manager() override {
    return &subscriptions_;
  }
  ResourceSamplerRegistry * sampler_registry() override {
    return &samplers_;
  }
  TransportRegistry * transport_registry() override {
    return &transports_;
  }
  TypeSchemaProvider * type_schemas() override {
    return this;
  }
  std::optional<json> message_schema(const std::string &) override {
    return std::nullopt;
  }
  std::optional<json> type_info(const std::string &) override {
    return std::nullopt;
  }
  std::shared_ptr<const json> service_type_info(const std::string &) override {
    return nullptr;
  }
  std::shared_ptr<const json> action_type_info(const std::string &) override {
    return nullptr;
  }
  std::shared_ptr<SSEClientTracker> sse_client_tracker() override {
    return sse_tracker_;
  }

 private:
  std::shared_ptr<SSEClientTracker> sse_tracker_ = std::make_shared<SSEClientTracker>(4);
  PluginManager plugins_;
  SubscriptionManager subscriptions_;
  ResourceSamplerRegistry samplers_;
  TransportRegistry transports_;
};

class BlockingAuditSink : public RequestAuditSink {
 public:
  bool write(const RequestAuditEntry & entry) override {
    std::unique_lock<std::mutex> lock(mutex_);
    ++started_;
    changed_.notify_all();
    if (!changed_.wait_for(lock, 15s, [this] {
          return released_;
        })) {
      return false;
    }
    if (entry.path != kVersionPath || entry.status != 200) {
      return false;
    }
    if (entry.method == "GET") {
      ++burst_written_;
    } else if (entry.method == "HEAD") {
      if (std::exchange(reject_next_probe_, false)) {
        return false;
      }
      ++probes_written_;
    } else {
      return false;
    }
    changed_.notify_all();
    return true;
  }

  bool wait_for_first_write() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 3s, [this] {
      return started_ > 0;
    });
  }

  bool wait_for_writes(std::size_t burst, std::size_t probes) {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 3s, [this, burst, probes] {
      return burst_written_ >= burst && probes_written_ >= probes;
    });
  }

  std::size_t burst_written() {
    std::lock_guard<std::mutex> lock(mutex_);
    return burst_written_;
  }

  std::size_t attempted_writes() {
    std::lock_guard<std::mutex> lock(mutex_);
    return started_;
  }

  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    changed_.notify_all();
  }

  void reject_next_probe() {
    std::lock_guard<std::mutex> lock(mutex_);
    reject_next_probe_ = true;
  }

 private:
  std::mutex mutex_;
  std::condition_variable changed_;
  std::size_t started_{0};
  std::size_t burst_written_{0};
  std::size_t probes_written_{0};
  bool released_{false};
  bool reject_next_probe_{false};
};

class RequestAuditHttp : public testing::Test {
 protected:
  void start_server(const AuthConfig & auth = {}) {
    RestConfig config;
    config.bind_wait_sec = 0;
    config.http_thread_pool_size = 4;
    config.audit.enabled = true;
    config.audit.record_for = AuthRequirement::ALL;
    config.audit.exclude_paths = {kHealthPath};
    config.audit.byte_budget = kByteBudget;
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    std::string error;
    do {
      port_ = test_support::reserve_local_port();
      ASSERT_NE(port_, 0);
      auto sink = std::make_unique<BlockingAuditSink>();
      auto * receiver = sink.get();
      auto server = std::make_unique<RESTServer>(services_, nullptr, "127.0.0.1", port_, CorsConfig{}, auth,
                                                 RateLimitConfig{}, config, TlsConfig{}, std::move(sink));
      if (server->bind(error) == BindResult::kBound) {
        server_ = std::move(server);
        sink_ = receiver;
        serving_ = std::async(std::launch::async, [this] {
          server_->start();
        });
        return;
      }
    } while (std::chrono::steady_clock::now() < deadline);
    FAIL() << error;
  }

  void TearDown() override {
    if (server_) {
      sink_->release();
    }
    // A failed startup probe may race the server entering listen(). Wait for
    // readiness or exit before stopping the listener.
    if (serving_.valid()) {
      while (!server_->is_running() && serving_.wait_for(5ms) != std::future_status::ready) {
      }
      if (server_->is_running()) {
        server_->stop();
      }
      serving_.get();
    }
    server_.reset();
  }

  static void configure(httplib::Client & client) {
    client.set_connection_timeout(2s);
    client.set_read_timeout(2s);
    client.set_write_timeout(2s);
  }

  json health(httplib::Client & client) {
    const auto response = client.Get(kHealthPath);
    EXPECT_TRUE(response);
    if (!response) {
      return nullptr;
    }
    EXPECT_EQ(response->status, 200);
    auto body = json::parse(response->body);
    EXPECT_EQ(body.at("status"), "healthy");
    return body.at("x-medkit-audit");
  }

  static bool version_received(httplib::Client & client) {
    const auto response = client.Get(kVersionPath);
    if (!response || response->status != 200) {
      return false;
    }
    const auto body = json::parse(response->body, nullptr, false);
    return body.contains("items") && body["items"].is_array() && body["items"].size() == 1 &&
           body["items"][0].contains("vendor_info");
  }

  static bool version_probe_received(httplib::Client & client) {
    const auto response = client.Head(kVersionPath);
    return response && response->status == 200 && response->body.empty();
  }

  AuditGatewayServices services_;
  int port_{0};
  BlockingAuditSink * sink_{nullptr};
  std::unique_ptr<RESTServer> server_;
  std::future<void> serving_;
};

TEST_F(RequestAuditHttp, ServesAndCountsRequestsWhileReceiverIsBlocked) {
  ASSERT_NO_FATAL_FAILURE(start_server());
  httplib::Client client("127.0.0.1", port_);
  configure(client);

  const auto initial = health(client);
  ASSERT_TRUE(initial.at("dropped").is_number_unsigned());
  EXPECT_EQ(initial, (json{{"dropped", 0}, {"healthy", true}}));
  ASSERT_TRUE(version_received(client));
  ASSERT_TRUE(sink_->wait_for_first_write());

  constexpr std::size_t kPerClient = 24;
  std::array<std::future<std::size_t>, 4> requests;
  for (auto & request : requests) {
    request = std::async(std::launch::async, [this] {
      httplib::Client worker("127.0.0.1", port_);
      configure(worker);
      std::size_t complete = 0;
      while (complete < kPerClient && version_received(worker)) {
        ++complete;
      }
      return complete;
    });
  }
  std::size_t completed = 1;
  for (auto & request : requests) {
    completed += request.get();
  }
  ASSERT_EQ(completed, 1 + requests.size() * kPerClient);

  const auto pressure = health(client);
  EXPECT_EQ(pressure.at("healthy"), true);
  const auto dropped = pressure.at("dropped").get<std::size_t>();
  ASSERT_GT(dropped, 0u);
  ASSERT_LT(dropped, completed);
  const auto expected_burst = completed - dropped;
  ASSERT_GE(expected_burst, 2u);
  EXPECT_EQ(sink_->burst_written(), 0u);

  sink_->release();
  ASSERT_TRUE(sink_->wait_for_writes(expected_burst, 0));
  ASSERT_TRUE(version_probe_received(client));
  ASSERT_TRUE(sink_->wait_for_writes(expected_burst, 1));
  const auto delivered = sink_->burst_written();
  EXPECT_EQ(delivered + dropped, completed);
  EXPECT_EQ(health(client), pressure);

  sink_->reject_next_probe();
  ASSERT_TRUE(version_probe_received(client));
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  auto failed = health(client);
  while (failed.at("healthy") == true && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
    failed = health(client);
  }
  ASSERT_EQ(failed, (json{{"dropped", dropped + 1}, {"healthy", false}}));
  ASSERT_TRUE(version_probe_received(client));
  ASSERT_TRUE(sink_->wait_for_writes(expected_burst, 2));
  EXPECT_EQ(health(client), failed);
  std::cout << "Audit HTTP pressure: completed=" << completed << " admitted=" << delivered << " dropped=" << dropped
            << " byte_budget=" << kByteBudget << '\n';
}

TEST_F(RequestAuditHttp, PublicHeadUsesReducedHealthRepresentation) {
  AuthConfig auth;
  auth.enabled = true;
  auth.require_auth_for = AuthRequirement::ALL;
  auth.public_routes = {"HEAD /api/v1/health"};
  ASSERT_NO_FATAL_FAILURE(start_server(auth));
  httplib::Client client("127.0.0.1", port_);
  configure(client);

  const auto get = client.Get(kHealthPath);
  ASSERT_TRUE(get);
  EXPECT_EQ(get->status, 401);

  const json reduced = {{"status", "healthy"},
                        {"timestamp", std::chrono::system_clock::now().time_since_epoch().count()},
                        {"warning_schema_version", kWarningSchemaVersion},
                        {"warnings", json::array()},
                        {"x-medkit-reduced", true}};
  const auto head = client.Head(kHealthPath, {{"Accept-Encoding", "identity"}});
  ASSERT_TRUE(head);
  EXPECT_EQ(head->status, 200);
  EXPECT_TRUE(head->body.empty());
  EXPECT_EQ(head->get_header_value("Content-Length"), std::to_string(reduced.dump(2).size()));
}

TEST_F(RequestAuditHttp, DropsOversizedLocalCascadeWithoutChangingFaultReply) {
  const json acknowledgement = {{"auto_cleared_codes", {"RELATED", std::string(kByteBudget + 1, 'x')}}};
  services_.add_fault_component("local_ecu", acknowledgement);
  ASSERT_NO_FATAL_FAILURE(start_server());
  httplib::Client client("127.0.0.1", port_);
  configure(client);

  const auto clear = client.Delete("/api/v1/components/local_ecu/faults/PRIMARY");
  ASSERT_TRUE(clear);
  EXPECT_EQ(clear->status, 200);
  EXPECT_EQ(json::parse(clear->body), acknowledgement);
  const json expected_audit = {{"dropped", 1}, {"healthy", true}};
  EXPECT_EQ(health(client), expected_audit);

  sink_->release();
  ASSERT_TRUE(version_probe_received(client));
  ASSERT_TRUE(sink_->wait_for_writes(0, 1));
  EXPECT_EQ(sink_->attempted_writes(), 1u);
  EXPECT_EQ(health(client), expected_audit);
}

}  // namespace
}  // namespace ros2_medkit_gateway
