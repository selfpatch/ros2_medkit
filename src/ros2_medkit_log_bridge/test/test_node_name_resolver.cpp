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

#include <chrono>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ros2_medkit_log_bridge/node_name_resolver.hpp"

using ros2_medkit_log_bridge::NodeNameResolver;
using std::chrono::milliseconds;

namespace {

// A graph whose node list the test changes between calls. Counts queries so a
// test can check when the resolver went to the graph.
struct FakeGraph {
  std::vector<std::string> nodes;
  bool fail{false};
  int queries{0};
  // Set by the test when the graph changed; read and cleared by the resolver,
  // like rclcpp::Event::check_and_clear().
  bool changed{false};

  NodeNameResolver::GraphQuery query() {
    return [this]() {
      ++queries;
      if (fail) {
        throw std::runtime_error("graph not available");
      }
      return nodes;
    };
  }

  NodeNameResolver::GraphChanged changed_flag() {
    return [this]() {
      const bool was = changed;
      changed = false;
      return was;
    };
  }
};

const NodeNameResolver::Clock::time_point kT0{};

}  // namespace

TEST(NodeNameResolver, LoggerNameOf_DotsTheNamespace) {
  EXPECT_EQ(NodeNameResolver::logger_name_of("/cell_7/line_b/station_03/qa_edge"), "cell_7.line_b.station_03.qa_edge");
  EXPECT_EQ(NodeNameResolver::logger_name_of("/planner_server"), "planner_server");
}

TEST(NodeNameResolver, LongestMatch_PicksTheLongestKnownPrefix) {
  const std::unordered_map<std::string, std::string> known = {
      {"robot1", "/robot1"},
      {"robot1.planner_server", "/robot1/planner_server"},
      {"controller_manager", "/controller_manager"},
  };
  // Namespaced node, with and without a sub-logger.
  EXPECT_EQ(NodeNameResolver::longest_match("robot1.planner_server", known), "/robot1/planner_server");
  EXPECT_EQ(NodeNameResolver::longest_match("robot1.planner_server.costmap", known), "/robot1/planner_server");
  // A root node's sub-logger still resolves to the root node.
  EXPECT_EQ(NodeNameResolver::longest_match("robot1.other", known), "/robot1");
  EXPECT_EQ(NodeNameResolver::longest_match("controller_manager.resource_manager", known), "/controller_manager");
  // Prefixes match whole segments only: "robot" is not "robot1".
  EXPECT_EQ(NodeNameResolver::longest_match("robot.x", known), "");
  EXPECT_EQ(NodeNameResolver::longest_match("robot1_planner.x", known), "");
  EXPECT_EQ(NodeNameResolver::longest_match("", known), "");
}

TEST(NodeNameResolver, Resolve_NameWithoutDotNeverQueriesTheGraph) {
  FakeGraph graph{{"/planner_server"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000));
  EXPECT_EQ(resolver.resolve("planner_server", kT0), "");
  EXPECT_EQ(graph.queries, 0);
}

TEST(NodeNameResolver, Resolve_FindsANamespacedNodeAndItsSubLogger) {
  FakeGraph graph{{"/cell_7/line_b/station_03/qa_edge", "/cell_7/line_b/station_04/qa_edge"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000));
  EXPECT_EQ(resolver.resolve("cell_7.line_b.station_03.qa_edge", kT0), "/cell_7/line_b/station_03/qa_edge");
  EXPECT_EQ(resolver.resolve("cell_7.line_b.station_04.qa_edge.sub", kT0), "/cell_7/line_b/station_04/qa_edge");
  // Hits are served from the loaded list.
  EXPECT_EQ(graph.queries, 1);
}

TEST(NodeNameResolver, Resolve_MissReloadsAtMostOncePerInterval) {
  FakeGraph graph;
  NodeNameResolver resolver(graph.query(), milliseconds(1000));
  // First miss loads the (empty) list.
  EXPECT_EQ(resolver.resolve("robot1.late_node", kT0), "");
  EXPECT_EQ(graph.queries, 1);

  // The node appears, but the next miss is inside the interval: no reload.
  graph.nodes = {"/robot1/late_node"};
  EXPECT_EQ(resolver.resolve("robot1.late_node", kT0 + milliseconds(999)), "");
  EXPECT_EQ(graph.queries, 1);

  // At the interval the miss reloads and finds it.
  EXPECT_EQ(resolver.resolve("robot1.late_node", kT0 + milliseconds(1000)), "/robot1/late_node");
  EXPECT_EQ(graph.queries, 2);
  EXPECT_EQ(resolver.refresh_count(), 2u);
}

TEST(NodeNameResolver, Resolve_NodeThatLeftTheGraphIsAMiss) {
  FakeGraph graph{{"/robot1/arm"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000));
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0), "/robot1/arm");
  graph.nodes = {"/robot1/other"};
  // Another miss after the interval reloads; the old node is gone from the list.
  EXPECT_EQ(resolver.resolve("robot1.other", kT0 + milliseconds(1000)), "/robot1/other");
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0 + milliseconds(2000)), "");
}

TEST(NodeNameResolver, Resolve_FailingQueryKeepsTheLastList) {
  FakeGraph graph{{"/robot1/arm"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000));
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0), "/robot1/arm");

  graph.fail = true;
  // A miss tries to reload; the query throws and nothing escapes.
  EXPECT_NO_THROW(EXPECT_EQ(resolver.resolve("robot1.new", kT0 + milliseconds(1000)), ""));
  EXPECT_EQ(graph.queries, 2);
  // The list loaded before the failure still answers.
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0 + milliseconds(1000)), "/robot1/arm");
  // A failing query is held to the interval too.
  EXPECT_EQ(resolver.resolve("robot1.new", kT0 + milliseconds(1500)), "");
  EXPECT_EQ(graph.queries, 2);
}

TEST(NodeNameResolver, Resolve_GraphChangeReloadsEvenOnAHit) {
  // The list was loaded with /robot1; /robot1/arm starts later and logs as
  // robot1.arm, which also matches robot1. Without a reload on graph change the
  // hit on /robot1 would never reload, and the fault would stay on /robot1.
  FakeGraph graph{{"/robot1"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000), graph.changed_flag());
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0), "/robot1");
  EXPECT_EQ(graph.queries, 1);

  graph.nodes = {"/robot1", "/robot1/arm"};
  graph.changed = true;
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0 + milliseconds(1000)), "/robot1/arm");
  EXPECT_EQ(graph.queries, 2);
}

TEST(NodeNameResolver, Resolve_GraphChangeWithinTheIntervalReloadsAfterIt) {
  FakeGraph graph{{"/robot1"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000), graph.changed_flag());
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0), "/robot1");

  // The change is seen inside the interval: no reload yet, still at most once
  // per interval.
  graph.nodes = {"/robot1", "/robot1/arm"};
  graph.changed = true;
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0 + milliseconds(500)), "/robot1");
  EXPECT_EQ(graph.queries, 1);
  EXPECT_FALSE(graph.changed);  // the resolver took the change

  // It is remembered: the first lookup after the interval reloads.
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0 + milliseconds(1000)), "/robot1/arm");
  EXPECT_EQ(graph.queries, 2);
}

TEST(NodeNameResolver, Resolve_HitWithoutGraphChangeDoesNotReload) {
  FakeGraph graph{{"/robot1/arm"}};
  NodeNameResolver resolver(graph.query(), milliseconds(1000), graph.changed_flag());
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0), "/robot1/arm");
  EXPECT_EQ(resolver.resolve("robot1.arm", kT0 + milliseconds(5000)), "/robot1/arm");
  EXPECT_EQ(graph.queries, 1);
}
