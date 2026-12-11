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

#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/config.hpp"
#include "ros2_medkit_gateway/core/http/request_audit.hpp"

namespace ros2_medkit_gateway {
namespace {

TEST(RequestAudit, ConfigFiltersByModeAndPath) {
  AuditConfig config;
  EXPECT_FALSE(RequestAuditFilter(config).records("PUT", "/api/v1/configurations/value"));
  config.record_for = AuthRequirement::ALL;
  config.exclude_paths = {"/api/v1/health", "/api/v1/docs/**", "/api/v1/apps/*/data"};
  EXPECT_FALSE(RequestAuditFilter(config).records("GET", "/api/v1/apps"));

  config.enabled = true;
  const RequestAuditFilter all(config);
  EXPECT_TRUE(all.records("GET", "/api/v1/docs-extra"));
  EXPECT_FALSE(all.records("GET", "/api/v1/health"));
  EXPECT_FALSE(all.records("GET", "/api/v1/docs/apps/example"));
  EXPECT_FALSE(all.records("GET", "/api/v1/apps/node/data"));
  EXPECT_FALSE(all.records("GET", "/api/v1/apps/*/data"));
  EXPECT_TRUE(all.records("GET", "/api/v1/apps/a/b/data"));
  EXPECT_TRUE(all.records("GET", "/api/v1/apps//data"));
  EXPECT_FALSE(all.records("GET", "/api/v1/docs/"));
  EXPECT_FALSE(all.records("GET", ""));

  config.exclude_paths.clear();
  EXPECT_TRUE(RequestAuditFilter(config).records("GET", "/api/v1/health"));
  config.record_for = AuthRequirement::WRITE;
  EXPECT_TRUE(RequestAuditFilter(config).records("POST", "/api/v1/auth/revoke"));
  config.exclude_paths = {"/api/v1/auth/revoke", "/api/v1/docs/v1.*/**"};
  const RequestAuditFilter writes(config);
  for (const auto * method : {"POST", "PUT", "PATCH", "DELETE"}) {
    EXPECT_TRUE(writes.records(method, "/api/v1/configurations/value"));
  }
  for (const auto * method : {"GET", "HEAD", "OPTIONS"}) {
    EXPECT_FALSE(writes.records(method, "/api/v1/configurations/value"));
  }
  EXPECT_FALSE(writes.records("POST", "/api/v1/auth/revoke"));
  EXPECT_TRUE(writes.records("POST", "/api/v1/auth/authorize"));
  EXPECT_FALSE(writes.records("POST", "/api/v1/docs/v1.4/api"));
  EXPECT_TRUE(writes.records("POST", "/api/v1/docs/v1x4/api"));
  config.record_for = AuthRequirement::NONE;
  const RequestAuditFilter none(config);
  EXPECT_FALSE(none.records("GET", "/api/v1/configurations/value"));
  EXPECT_FALSE(none.records("PUT", "/api/v1/configurations/value"));
}

class ControlledSink : public RequestAuditSink {
 public:
  explicit ControlledSink(std::future<void> release) : release_(std::move(release)) {
  }

  bool write(const RequestAuditEntry & entry) override {
    paths.push_back(entry.path);
    timestamps.push_back(entry.response_time_unix_ms);
    if (paths.size() == 1) {
      started.set_value();
      if (release_.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
        return false;
      }
    }
    if (entry.path == "/failed") {
      throw std::runtime_error("controlled sink failure");
    }
    return entry.path != "/filtered";
  }

  std::promise<void> started;
  std::vector<std::string> paths;
  std::vector<std::int64_t> timestamps;

 private:
  std::future<void> release_;
};

TEST(RequestAudit, BoundsQueueAndDrainsAfterSinkFailures) {
  std::promise<void> release;
  auto sink = std::make_unique<ControlledSink>(release.get_future());
  auto started = sink->started.get_future();
  auto * observed = sink.get();
  AsyncRequestAudit audit(std::move(sink), 3);

  audit.enqueue({"PUT", "/in-flight", 200, 1, {}, {}, {}});
  const auto status = started.wait_for(std::chrono::seconds(5));
  ASSERT_EQ(status, std::future_status::ready);

  audit.enqueue({"PUT", "/failed", 200, 2, {}, {}, {}});
  audit.enqueue({"PUT", "/filtered", 200, 3, {}, {}, {}});
  audit.enqueue({"PUT", "/written", 200, 4, {}, {}, {}});
  audit.enqueue({"PUT", "/overflow", 200, 5, {}, {}, {}});
  EXPECT_EQ(audit.audit_dropped_writes(), 1u);
  EXPECT_TRUE(audit.audit_healthy());

  release.set_value();
  audit.drain();
  EXPECT_EQ(observed->paths, (std::vector<std::string>{"/in-flight", "/failed", "/filtered", "/written"}));
  EXPECT_EQ(observed->timestamps, (std::vector<std::int64_t>{1, 2, 3, 4}));
  EXPECT_EQ(audit.audit_dropped_writes(), 3u);
  EXPECT_FALSE(audit.audit_healthy());
}

TEST(RequestAudit, ChargesOwnedCapacityWhileReceiverHoldsAnEntry) {
  std::promise<void> release;
  auto sink = std::make_unique<ControlledSink>(release.get_future());
  auto started = sink->started.get_future();
  auto * observed = sink.get();
  AsyncRequestAudit audit(std::move(sink), AsyncRequestAudit::kDefaultCapacity, 7000);

  RequestAuditEntry large{"PUT", "/in-flight", 200, 1, {}, {}, {"RELATED"}};
  large.auto_cleared_codes.front().reserve(4096);
  audit.enqueue(std::move(large));
  ASSERT_EQ(started.wait_for(std::chrono::seconds(5)), std::future_status::ready);

  // Both entries fit on their own. The first one's reserved capacity still
  // counts while the receiver holds it, even though its string is short.
  audit.enqueue({"PUT", "/pressure", 200, 2, {}, {}, {std::string(4096, 'x')}});
  audit.enqueue({"PUT", "/oversized", 200, 3, {}, {}, {std::string(8000, 'x')}});
  audit.enqueue({"PUT", "/fits", 200, 4, {}, {}, {}});
  EXPECT_EQ(audit.audit_dropped_writes(), 2u);
  EXPECT_TRUE(audit.audit_healthy());

  release.set_value();
  audit.drain();
  EXPECT_EQ(observed->paths, (std::vector<std::string>{"/in-flight", "/fits"}));
  EXPECT_EQ(audit.audit_dropped_writes(), 2u);
  EXPECT_TRUE(audit.audit_healthy());
}

}  // namespace
}  // namespace ros2_medkit_gateway
