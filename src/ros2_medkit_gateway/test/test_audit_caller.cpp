// Copyright 2025 bburda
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

#include <random>
#include <string>
#include <utility>

#include "ros2_medkit_gateway/core/auth/auth.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_http_types.hpp"
#include "ros2_medkit_gateway/http/detail/request_context.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

namespace ros2_medkit_gateway {
namespace {

std::string generated_secret() {
  std::random_device random;
  std::uniform_int_distribution<int> digit(0, 15);
  std::string value(48, ' ');
  for (auto & ch : value) {
    ch = "0123456789abcdef"[digit(random)];
  }
  return value;
}

class AuditCallerTest : public ::testing::Test {
 protected:
  const std::string admin_secret_ = generated_secret();
  const std::string viewer_secret_ = generated_secret();
  const AuthConfig config_ = AuthConfigBuilder()
                                 .with_enabled(true)
                                 .with_jwt_secret(generated_secret())
                                 .with_require_auth_for(AuthRequirement::WRITE)
                                 .add_client("audit_admin", admin_secret_, UserRole::ADMIN)
                                 .add_client("audit_viewer", viewer_secret_, UserRole::VIEWER)
                                 .build();
  AuthManager manager_{config_};
  AuthMiddleware middleware_{config_, &manager_};

  void SetUp() override {
    manager_.add_route_permissions(AuthConfig::residual_route_permissions());
    manager_.add_route_permissions({{UserRole::VIEWER, {"GET:/api/v1/components"}}});
  }

  void TearDown() override {
    http::detail::request_context = {};
  }
};

TEST_F(AuditCallerTest, WritesDistinguishAllowedDeniedAndUnverifiedCallers) {
  const auto admin = manager_.authenticate("audit_admin", admin_secret_);
  const auto viewer = manager_.authenticate("audit_viewer", viewer_secret_);
  ASSERT_TRUE(admin.has_value());
  ASSERT_TRUE(viewer.has_value());

  const std::string path = "/api/v1/components/sensor/data/value";
  const auto allowed = middleware_.process({"PUT", path, "Bearer " + admin->access_token});
  EXPECT_TRUE(allowed.allowed);
  ASSERT_TRUE(allowed.caller.has_value());
  EXPECT_EQ(allowed.caller->sub, "audit_admin");
  EXPECT_EQ(allowed.caller->role, UserRole::ADMIN);

  const auto denied = middleware_.process({"PUT", path, "Bearer " + viewer->access_token});
  EXPECT_FALSE(denied.allowed);
  EXPECT_EQ(denied.status_code, 403);
  ASSERT_TRUE(denied.caller.has_value());
  EXPECT_EQ(denied.caller->sub, "audit_viewer");
  EXPECT_EQ(denied.caller->role, UserRole::VIEWER);

  const auto invalid = middleware_.process({"PUT", path, "Bearer " + generated_secret()});
  EXPECT_FALSE(invalid.allowed);
  EXPECT_EQ(invalid.status_code, 401);
  EXPECT_FALSE(invalid.caller.has_value());
}

TEST_F(AuditCallerTest, PublicReadExposesVerifiedCallerOnlyOnTheBoundRequest) {
  const auto viewer = manager_.authenticate("audit_viewer", viewer_secret_);
  ASSERT_TRUE(viewer.has_value());
  httplib::Request request;
  request.method = "GET";
  request.path = "/api/v1/components";
  request.set_header("X-Client-Id", "unverified");

  const auto anonymous = middleware_.process(AuthMiddleware::from_httplib_request(request));
  EXPECT_TRUE(anonymous.allowed);
  EXPECT_FALSE(anonymous.caller.has_value());
  const auto invalid = middleware_.process({"GET", request.path, "Bearer " + generated_secret()});
  EXPECT_TRUE(invalid.allowed);
  EXPECT_FALSE(invalid.caller.has_value());

  request.set_header("Authorization", "Bearer " + viewer->access_token);
  const http::TypedRequest typed(request);
  const PluginRequest plugin(&request);
  EXPECT_EQ(typed.caller(), nullptr);
  EXPECT_EQ(plugin.caller(), nullptr);

  auto result = middleware_.process(AuthMiddleware::from_httplib_request(request));
  ASSERT_TRUE(result.allowed);
  ASSERT_TRUE(result.caller.has_value());
  auto & context = http::detail::request_context;
  context.request = &request;
  context.caller = std::move(result.caller);

  for (const auto * caller : {typed.caller(), plugin.caller()}) {
    ASSERT_NE(caller, nullptr);
    EXPECT_EQ(caller->sub, "audit_viewer");
    EXPECT_EQ(caller->role, UserRole::VIEWER);
  }

  const httplib::Request other = request;
  EXPECT_EQ(http::TypedRequest(other).caller(), nullptr);
  EXPECT_EQ(PluginRequest(&other).caller(), nullptr);
  context = {};
  EXPECT_EQ(typed.caller(), nullptr);
  EXPECT_EQ(plugin.caller(), nullptr);
}

}  // namespace
}  // namespace ros2_medkit_gateway
