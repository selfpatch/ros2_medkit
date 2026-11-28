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
