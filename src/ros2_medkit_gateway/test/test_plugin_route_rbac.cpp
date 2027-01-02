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

#include <thread>

#include "ros2_medkit_gateway/core/auth/auth_middleware.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"

using namespace ros2_medkit_gateway;

namespace {
class MockRbacPlugin : public GatewayPlugin {
 public:
  std::string name() const override {
    return "mock_rbac";
  }
  void configure(const json &) override {
  }
  std::vector<PluginRoute> get_routes() override {
    auto respond = [](const PluginRequest &, PluginResponse & res) {
      res.send_json({{"plugin", true}});
    };
    return {
        {"GET", "x-test/private", respond},
        {"GET", R"(x-test/([^/]+))", respond, UserRole::VIEWER},
        {"POST", R"(x-test/([^/]+))", respond, UserRole::OPERATOR},
        {"PUT", R"(components/([^/]+)/configurations/([^/]+))", respond, UserRole::VIEWER},
    };
  }
};

}  // namespace

TEST(PluginRouteRbacTest, MountedRoutesUseDeclaredRolesWithoutChangingCoreAccess) {
  PluginManager mgr;
  mgr.add_plugin(std::make_unique<MockRbacPlugin>());
  mgr.configure_plugins();

  auto config = AuthConfigBuilder()
                    .with_enabled(true)
                    .with_jwt_secret("test_secret_for_plugin_routes_123456")
                    .with_require_auth_for(AuthRequirement::ALL)
                    .add_client("viewer", "viewer-secret", UserRole::VIEWER)
                    .add_client("operator", "operator-secret", UserRole::OPERATOR)
                    .add_client("admin", "admin-secret", UserRole::ADMIN)
                    .build();
  AuthManager auth(config);
  auth.add_route_permissions(AuthConfig::residual_route_permissions());
  auto viewer = auth.authenticate("viewer", "viewer-secret");
  auto op = auth.authenticate("operator", "operator-secret");
  auto admin = auth.authenticate("admin", "admin-secret");
  ASSERT_TRUE(viewer.has_value());
  ASSERT_TRUE(op.has_value());
  ASSERT_TRUE(admin.has_value());

  AuthMiddleware middleware(config, &auth);
  httplib::Server srv;
  srv.set_pre_routing_handler([&](const httplib::Request & req, httplib::Response & res) {
    auto result = middleware.process(AuthMiddleware::from_httplib_request(req));
    AuthMiddleware::apply_to_response(result, res);
    if (!result.allowed) {
      res.set_header("Connection", "close");
    }
    return result.allowed ? httplib::Server::HandlerResponse::Unhandled : httplib::Server::HandlerResponse::Handled;
  });
  const std::string core_pattern = R"(/api/v1/components/([^/]+)/configurations/([^/]+))";
  srv.Put(core_pattern, [](const httplib::Request &, httplib::Response & res) {
    res.set_content("core", "text/plain");
  });
  auth.add_core_route_pattern("PUT", core_pattern);
  mgr.register_routes(srv, "/api/v1", &auth);

  const auto port = srv.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread server_thread([&srv]() {
    srv.listen_after_bind();
  });
  srv.wait_until_ready();
  httplib::Client cli("127.0.0.1", port);
  const httplib::Headers viewer_header{{"Authorization", "Bearer " + viewer->access_token}};
  const httplib::Headers op_header{{"Authorization", "Bearer " + op->access_token}};
  const httplib::Headers admin_header{{"Authorization", "Bearer " + admin->access_token}};
  auto anonymous = cli.Get("/api/v1/x-test/public");
  auto public_read = cli.Get("/api/v1/x-test/public", viewer_header);
  auto private_read = cli.Get("/api/v1/x-test/private", viewer_header);
  auto admin_read = cli.Get("/api/v1/x-test/private", admin_header);
  auto viewer_write = cli.Post("/api/v1/x-test/public", viewer_header, "", "application/json");
  auto op_write = cli.Post("/api/v1/x-test/public", op_header, "", "application/json");
  auto core_denied =
      cli.Put("/api/v1/components/engine/configurations/threshold", viewer_header, "", "application/json");
  auto core_admin = cli.Put("/api/v1/components/engine/configurations/threshold", admin_header, "", "application/json");
  srv.stop();
  server_thread.join();

  ASSERT_TRUE(anonymous);
  EXPECT_EQ(anonymous->status, 401);
  ASSERT_TRUE(public_read);
  EXPECT_EQ(public_read->status, 200);
  ASSERT_TRUE(private_read);
  EXPECT_EQ(private_read->status, 403);
  ASSERT_TRUE(admin_read);
  EXPECT_EQ(admin_read->status, 200);
  ASSERT_TRUE(viewer_write);
  EXPECT_EQ(viewer_write->status, 403);
  ASSERT_TRUE(op_write);
  EXPECT_EQ(op_write->status, 200);
  ASSERT_TRUE(core_denied);
  EXPECT_EQ(core_denied->status, 403);
  ASSERT_TRUE(core_admin);
  EXPECT_EQ(core_admin->status, 200);
  EXPECT_EQ(core_admin->body, "core");
}
