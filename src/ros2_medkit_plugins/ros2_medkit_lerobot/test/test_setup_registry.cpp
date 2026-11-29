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

#include <gtest/gtest.h>

#include <nlohmann/json.hpp>
#include <string>

#include "ros2_medkit_lerobot/setup_registry.hpp"

using ros2_medkit_lerobot::Limits;
using ros2_medkit_lerobot::parse_setup;
using ros2_medkit_lerobot::SetupRegistry;
using Outcome = ros2_medkit_lerobot::SetupRegistry::Outcome;

namespace {

nlohmann::json setup(const std::string & component = "so101-lerobot", const std::string & node = "/_lerobot_medkit") {
  return {{"version", 1},
          {"node", node},
          {"component", {{"id", component}, {"name", "LeRobot so101"}, {"description", "so101_ros, act"}}},
          {"apps",
           {{{"id", component + "-policy"}, {"name", "policy"}, {"topics", {"/lerobot/so101/action"}}},
            {{"id", component + "-medkit"}, {"name", "medkit"}}}}};
}

std::string text(const nlohmann::json & j) {
  return j.dump();
}

bool always(const std::string &) {
  return true;
}

}  // namespace

TEST(ParseSetup, ReadsComponentAppsAndTopics) {
  const auto result = parse_setup(text(setup()), Limits{});
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.setup.component_id, "so101-lerobot");
  EXPECT_EQ(result.setup.node, "/_lerobot_medkit");
  ASSERT_EQ(result.setup.apps.size(), 2u);
  EXPECT_EQ(result.setup.apps[0].id, "so101-lerobot-policy");
  EXPECT_EQ(result.setup.apps[0].topics, std::vector<std::string>{"/lerobot/so101/action"});
  EXPECT_EQ(result.setup.apps[1].name, "medkit");
}

TEST(ParseSetup, NameDefaultsToId) {
  auto j = setup();
  j["component"].erase("name");
  j["apps"][1].erase("name");
  const auto result = parse_setup(text(j), Limits{});
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.setup.component_name, "so101-lerobot");
  EXPECT_EQ(result.setup.apps[1].name, "so101-lerobot-medkit");
}

TEST(ParseSetup, RejectsWhatTheGatewayCouldNotServe) {
  struct Case {
    const char * what;
    nlohmann::json json;
  };
  auto with = [](auto change) {
    auto j = setup();
    change(j);
    return j;
  };
  const Case cases[] = {
      {"slash in component id", with([](auto & j) {
         j["component"]["id"] = "so101/lerobot";
       })},
      {"empty component id", with([](auto & j) {
         j["component"]["id"] = "";
       })},
      {"id of 257 characters", with([](auto & j) {
         j["component"]["id"] = std::string(257, 'a');
       })},
      {"app id with a space", with([](auto & j) {
         j["apps"][0]["id"] = "my policy";
       })},
      {"app id twice", with([](auto & j) {
         j["apps"][1]["id"] = j["apps"][0]["id"];
       })},
      {"app id equal to the component id", with([](auto & j) {
         j["apps"][0]["id"] = "so101-lerobot";
       })},
      {"relative topic", with([](auto & j) {
         j["apps"][0]["topics"] = {"action"};
       })},
      {"topic not a string", with([](auto & j) {
         j["apps"][0]["topics"] = {5};
       })},
      {"version 2", with([](auto & j) {
         j["version"] = 2;
       })},
      {"no version", with([](auto & j) {
         j.erase("version");
       })},
      {"node not absolute", with([](auto & j) {
         j["node"] = "lerobot_medkit";
       })},
      {"name not a string", with([](auto & j) {
         j["component"]["name"] = 7;
       })},
      {"apps not an array", with([](auto & j) {
         j["apps"] = "policy";
       })},
  };
  for (const auto & c : cases) {
    EXPECT_FALSE(parse_setup(text(c.json), Limits{}).ok) << c.what;
  }
  EXPECT_FALSE(parse_setup("{not json", Limits{}).ok);
  EXPECT_FALSE(parse_setup("[1, 2]", Limits{}).ok);
}

TEST(ParseSetup, BoundsHoldAtTheirLimit) {
  Limits limits;
  limits.max_apps = 2;
  limits.max_topics = 1;
  limits.max_text = 14;  // "so101_ros, act", the longest text
  EXPECT_TRUE(parse_setup(text(setup()), limits).ok);

  auto j = setup();
  j["apps"].push_back({{"id", "third"}});
  EXPECT_FALSE(parse_setup(text(j), limits).ok);
  j = setup();
  j["apps"][0]["topics"].push_back("/second");
  EXPECT_FALSE(parse_setup(text(j), limits).ok);
  j = setup();
  j["component"]["name"] = "LeRobot so101!!";  // 15
  EXPECT_FALSE(parse_setup(text(j), limits).ok);

  const auto body = text(setup());
  limits = Limits{};
  limits.max_bytes = body.size();
  EXPECT_TRUE(parse_setup(body, limits).ok);
  limits.max_bytes = body.size() - 1;
  EXPECT_FALSE(parse_setup(body, limits).ok);
}

TEST(SetupRegistry, AddChangeUnchanged) {
  SetupRegistry registry;
  EXPECT_EQ(registry.update(text(setup())).outcome, Outcome::kAdded);
  EXPECT_EQ(registry.update(text(setup())).outcome, Outcome::kUnchanged);
  auto j = setup();
  j["component"]["description"] = "so101_ros, diffusion";
  EXPECT_EQ(registry.update(text(j)).outcome, Outcome::kChanged);
  EXPECT_EQ(registry.size(), 1u);
}

TEST(SetupRegistry, EntitiesAreExternalAndOnlineWithTheirNode) {
  SetupRegistry registry;
  registry.update(text(setup("so101-lerobot", "/_lerobot_medkit_a")));
  registry.update(text(setup("koch-lerobot", "/_lerobot_medkit_b")));

  const auto entities = registry.entities([](const std::string & node) {
    return node == "/_lerobot_medkit_a";
  });
  ASSERT_EQ(entities.components.size(), 2u);
  for (const auto & component : entities.components) {
    EXPECT_TRUE(component.external.value_or(false)) << component.id;
    EXPECT_EQ(component.source, "plugin");
  }
  ASSERT_EQ(entities.apps.size(), 4u);
  for (const auto & app : entities.apps) {
    EXPECT_TRUE(app.external.value_or(false)) << app.id;
    const bool first = app.component_id == "so101-lerobot";
    EXPECT_EQ(app.is_online, first) << app.id;
    EXPECT_EQ(app.id.rfind(app.component_id + "-", 0), 0u) << app.id;
  }
  const auto & policy = entities.apps[2].id == "so101-lerobot-policy" ? entities.apps[2] : entities.apps[0];
  EXPECT_EQ(policy.topics.publishes, std::vector<std::string>{"/lerobot/so101/action"});
}

TEST(SetupRegistry, KeepsSetupWhenItsNodeIsGone) {
  SetupRegistry registry;
  registry.update(text(setup()));
  const auto entities = registry.entities([](const std::string &) {
    return false;
  });
  ASSERT_EQ(entities.components.size(), 1u);
  ASSERT_EQ(entities.apps.size(), 2u);
  EXPECT_FALSE(entities.apps[0].is_online);
}

TEST(SetupRegistry, AnIdNamesOneEntity) {
  SetupRegistry registry;
  ASSERT_EQ(registry.update(text(setup("a"))).outcome, Outcome::kAdded);
  auto j = setup("b");
  j["apps"][0]["id"] = "a-policy";  // already an app of component a
  const auto stolen_app = registry.update(text(j));
  EXPECT_EQ(stolen_app.outcome, Outcome::kRejected);
  EXPECT_NE(stolen_app.error.find("already belongs to component 'a'"), std::string::npos) << stolen_app.error;
  EXPECT_EQ(registry.update(text(setup("a-policy"))).outcome, Outcome::kRejected);
  EXPECT_EQ(registry.size(), 1u);
}

TEST(SetupRegistry, MaxSetupsBoundsNewComponentsOnly) {
  Limits limits;
  limits.max_setups = 1;
  SetupRegistry registry(limits);
  EXPECT_EQ(registry.update(text(setup("a"))).outcome, Outcome::kAdded);
  EXPECT_EQ(registry.update(text(setup("b"))).outcome, Outcome::kRejected);
  auto j = setup("a");
  j["component"]["description"] = "changed";
  EXPECT_EQ(registry.update(text(j)).outcome, Outcome::kChanged);
}

TEST(SetupRegistry, RejectedUpdateKeepsThePreviousSetup) {
  SetupRegistry registry;
  registry.update(text(setup()));
  auto j = setup();
  j["apps"][0]["id"] = "bad id";
  EXPECT_EQ(registry.update(text(j)).outcome, Outcome::kRejected);
  const auto entities = registry.entities(always);
  ASSERT_EQ(entities.apps.size(), 2u);
  EXPECT_EQ(entities.apps[0].id, "so101-lerobot-policy");
}

TEST(SetupRegistry, DescriptionsRebuildTheSameSetups) {
  SetupRegistry registry;
  registry.update(text(setup("a")));
  registry.update(text(setup("b")));
  SetupRegistry again;
  for (const auto & description : registry.descriptions()) {
    EXPECT_EQ(again.update(description).outcome, Outcome::kAdded);
  }
  EXPECT_EQ(again.size(), 2u);
  EXPECT_EQ(again.entities(always).apps.size(), 4u);
}

using RemoveOutcome = ros2_medkit_lerobot::SetupRegistry::RemoveOutcome;

bool never(const std::string &) {
  return false;
}

TEST(SetupRegistry, RemoveForgetsASetupWhoseNodeIsGone) {
  SetupRegistry registry;
  registry.update(text(setup("a")));
  registry.update(text(setup("b")));
  EXPECT_EQ(registry.remove("a", never), RemoveOutcome::kRemoved);
  EXPECT_EQ(registry.size(), 1u);
  const auto entities = registry.entities(never);
  ASSERT_EQ(entities.components.size(), 1u);
  EXPECT_EQ(entities.components[0].id, "b");
  EXPECT_EQ(entities.apps.size(), 2u);
  // Its description is gone too, so it is not saved and read back.
  ASSERT_EQ(registry.descriptions().size(), 1u);
  EXPECT_NE(registry.descriptions()[0].find("\"b\""), std::string::npos);
}

TEST(SetupRegistry, RemoveRefusesASetupWhoseNodeRuns) {
  SetupRegistry registry;
  registry.update(text(setup("a", "/_lerobot_medkit_a")));
  const auto only_a = [](const std::string & node) {
    return node == "/_lerobot_medkit_a";
  };
  EXPECT_EQ(registry.remove("a", only_a), RemoveOutcome::kOnline);
  EXPECT_EQ(registry.size(), 1u);
  EXPECT_EQ(registry.remove("nope", never), RemoveOutcome::kNotFound);
  // An app id is not a setup: only the component id removes one.
  EXPECT_EQ(registry.remove("a-policy", never), RemoveOutcome::kNotFound);
  EXPECT_EQ(registry.size(), 1u);
}

TEST(SetupRegistry, RemovedSetupFreesItsPlaceAndItsIds) {
  Limits limits;
  limits.max_setups = 1;
  SetupRegistry registry(limits);
  registry.update(text(setup("old")));
  EXPECT_EQ(registry.update(text(setup("new"))).outcome, Outcome::kRejected);  // max_setups
  EXPECT_EQ(registry.remove("old", never), RemoveOutcome::kRemoved);
  EXPECT_EQ(registry.update(text(setup("new"))).outcome, Outcome::kAdded);
  // The ids of a removed setup can be used again, by another component.
  EXPECT_EQ(registry.remove("new", never), RemoveOutcome::kRemoved);
  EXPECT_EQ(registry.update(text(setup("old-policy"))).outcome, Outcome::kAdded);
}
