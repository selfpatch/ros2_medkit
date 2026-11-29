// Copyright 2026 ahmedsleem109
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

// The plugin's state file: setups heard before a gateway restart are there after it.

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

#include "ros2_medkit_lerobot/lerobot_plugin.hpp"

using ros2_medkit_lerobot::LeRobotPlugin;
using RemoveOutcome = ros2_medkit_lerobot::SetupRegistry::RemoveOutcome;

// PluginRequest/PluginResponse are implemented in the gateway, not linked into
// this test: these stand-ins hand the route its path and keep what it sends.
namespace {
std::string g_path_id;
int g_status = 0;
nlohmann::json g_body;
}  // namespace

namespace ros2_medkit_gateway {
PluginRequest::PluginRequest(const void * impl) : impl_(impl) {
}
std::string PluginRequest::path_param(size_t index) const {
  return index == 1 ? g_path_id : std::string{};
}
std::string PluginRequest::header(const std::string & /*name*/) const {
  return {};
}
const std::string & PluginRequest::path() const {
  static const std::string empty;
  return empty;
}
const std::string & PluginRequest::body() const {
  static const std::string empty;
  return empty;
}
std::string PluginRequest::query_param(const std::string & /*name*/) const {
  return {};
}
PluginResponse::PluginResponse(void * impl) : impl_(impl) {
}
void PluginResponse::send_json(const nlohmann::json & data) {
  g_status = 200;
  g_body = data;
}
void PluginResponse::send_error(int status, const std::string & error_code, const std::string & message,
                                const nlohmann::json & /*parameters*/) {
  g_status = status;
  g_body = {{"error_code", error_code}, {"message", message}};
}
}  // namespace ros2_medkit_gateway

namespace {

std::string description(const std::string & id) {
  return nlohmann::json{
      {"version", 1}, {"node", "/_lerobot_medkit"}, {"component", {{"id", id}}}, {"apps", {{{"id", id + "-policy"}}}}}
      .dump();
}

std::string temp_path() {
  return testing::TempDir() + "lerobot_setups_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
         ".json";
}

}  // namespace

TEST(LeRobotPluginState, SetupsComeBackAfterARestart) {
  const auto path = temp_path();
  std::remove(path.c_str());
  {
    LeRobotPlugin plugin;
    plugin.configure({{"state_file", path}});
    plugin.on_description(description("so101-lerobot"));
    plugin.on_description(description("koch-lerobot"));
  }
  LeRobotPlugin restarted;
  restarted.configure({{"state_file", path}});
  EXPECT_EQ(restarted.registry().size(), 2u);
  const auto entities = restarted.introspect({}).new_entities;
  ASSERT_EQ(entities.apps.size(), 2u);
  EXPECT_FALSE(entities.apps[0].is_online);  // no node runs: offline, but there
  std::remove(path.c_str());
}

TEST(LeRobotPluginState, WithoutStateFileNothingIsKept) {
  LeRobotPlugin plugin;
  plugin.configure(nlohmann::json::object());
  plugin.on_description(description("so101-lerobot"));
  LeRobotPlugin restarted;
  restarted.configure(nlohmann::json::object());
  EXPECT_EQ(restarted.registry().size(), 0u);
}

TEST(LeRobotPluginState, AnUnreadableFileIsIgnored) {
  const auto path = temp_path();
  {
    std::ofstream out(path);
    out << "{not a list";
  }
  LeRobotPlugin plugin;
  plugin.configure({{"state_file", path}});
  EXPECT_EQ(plugin.registry().size(), 0u);
  plugin.on_description(description("so101-lerobot"));  // and it is rewritten
  LeRobotPlugin restarted;
  restarted.configure({{"state_file", path}});
  EXPECT_EQ(restarted.registry().size(), 1u);
  std::remove(path.c_str());
}

TEST(LeRobotPluginState, ARemovedSetupStaysGoneAfterARestart) {
  const auto path = temp_path();
  std::remove(path.c_str());
  {
    LeRobotPlugin plugin;
    plugin.configure({{"state_file", path}});
    plugin.on_description(description("old-lerobot"));
    plugin.on_description(description("so101-lerobot"));
    // No node runs here (no context): neither setup is in use.
    EXPECT_EQ(plugin.remove_setup("old-lerobot"), RemoveOutcome::kRemoved);
    EXPECT_EQ(plugin.remove_setup("old-lerobot"), RemoveOutcome::kNotFound);
  }
  LeRobotPlugin restarted;
  restarted.configure({{"state_file", path}});
  ASSERT_EQ(restarted.registry().size(), 1u);
  EXPECT_EQ(restarted.introspect({}).new_entities.components.at(0).id, "so101-lerobot");
  std::remove(path.c_str());
}

TEST(LeRobotPluginState, DeleteRouteAnswersForEachOutcome) {
  LeRobotPlugin plugin;
  plugin.configure(nlohmann::json::object());
  plugin.on_description(description("so101-lerobot"));
  const auto routes = plugin.get_routes();
  ASSERT_EQ(routes.size(), 1u);
  EXPECT_EQ(routes[0].method, "DELETE");
  EXPECT_EQ(routes[0].pattern, "components/([^/]+)/x-medkit-lerobot");
  ros2_medkit_gateway::PluginRequest request(nullptr);
  ros2_medkit_gateway::PluginResponse response(nullptr);

  g_path_id = "so101-lerobot";
  routes[0].handler(request, response);
  EXPECT_EQ(g_status, 200);
  EXPECT_EQ(g_body, (nlohmann::json{{"id", "so101-lerobot"}, {"removed", true}}));
  EXPECT_EQ(plugin.registry().size(), 0u);

  routes[0].handler(request, response);  // gone already
  EXPECT_EQ(g_status, 404);
  EXPECT_EQ(g_body["error_code"], "resource-not-found");
}

TEST(LeRobotPluginState, DeleteAnswers500WhenTheStateFileIsNotRewritten) {
  // A state file in a directory that does not exist: nothing can be written there.
  LeRobotPlugin plugin;
  plugin.configure({{"state_file", testing::TempDir() + "no_such_dir/lerobot_setups.json"}});
  plugin.on_description(description("so101-lerobot"));
  g_path_id = "so101-lerobot";
  ros2_medkit_gateway::PluginRequest request(nullptr);
  ros2_medkit_gateway::PluginResponse response(nullptr);
  plugin.get_routes()[0].handler(request, response);
  EXPECT_EQ(g_status, 500);
  EXPECT_EQ(g_body["error_code"], "internal-error");
  EXPECT_EQ(plugin.registry().size(), 0u);  // gone here, back after a restart
}
