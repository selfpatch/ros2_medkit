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

#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <string>
#include <thread>
#include <vector>

using namespace ros2_medkit_gateway;

static App mkapp(const std::string & id) {
  App a;
  a.id = id;
  a.name = id;
  a.component_id = "host";
  return a;
}
static Component mkcomp(const std::string & id) {
  Component c;
  c.id = id;
  c.name = id;
  return c;
}

TEST(EntityCacheIncremental, NoChangeDoesNotBumpGeneration) {
  ThreadSafeEntityCache c(64);
  std::vector<App> apps{mkapp("a"), mkapp("b")};
  c.update_all({}, {mkcomp("host")}, apps, {});
  uint64_t g = c.generation();
  c.update_all({}, {mkcomp("host")}, apps, {});  // identical
  EXPECT_EQ(c.generation(), g);                  // no bump
}

TEST(EntityCacheIncremental, AddRemoveUpdateReflected) {
  ThreadSafeEntityCache c(64);
  c.update_all({}, {mkcomp("host")}, {mkapp("a")}, {});
  uint64_t g = c.generation();
  auto a2 = mkapp("a");
  a2.name = "renamed";
  c.update_all({}, {mkcomp("host")}, {a2, mkapp("b")}, {});  // update a, add b
  EXPECT_GT(c.generation(), g);
  EXPECT_EQ(c.get_apps().size(), 2u);
  ASSERT_TRUE(c.get_app("a"));
  EXPECT_EQ(c.get_app("a")->name, "renamed");
  c.update_all({}, {mkcomp("host")}, {mkapp("b")}, {});  // remove a
  EXPECT_FALSE(c.get_app("a"));
  EXPECT_TRUE(c.get_app("b"));
  EXPECT_TRUE(c.validate().empty());
}

TEST(EntityCacheIncremental, AllRemovedBumpsGeneration) {
  ThreadSafeEntityCache c(64);
  c.update_all({}, {}, {mkapp("a")}, {});
  uint64_t g = c.generation();
  c.update_all({}, {}, {}, {});
  EXPECT_GT(c.generation(), g);
  EXPECT_EQ(c.get_apps().size(), 0u);
}

TEST(EntityCacheIncremental, DuplicateIdCollapsesLastWins) {
  ThreadSafeEntityCache c(64);
  auto a1 = mkapp("dup");
  a1.name = "first";
  auto a2 = mkapp("dup");
  a2.name = "second";
  c.update_all({}, {}, {a1, a2}, {});
  EXPECT_EQ(c.get_apps().size(), 1u);
  ASSERT_TRUE(c.get_app("dup"));
  EXPECT_EQ(c.get_app("dup")->name, "second");
}

TEST(EntityCacheIncremental, ChurnKeepsCapacityBounded) {
  ThreadSafeEntityCache c(64);
  for (int i = 0; i < 500; ++i) {
    std::vector<App> apps;
    apps.reserve(5);
    for (int k = 0; k < 5; ++k) {
      apps.push_back(mkapp("n" + std::to_string(i * 5 + k)));
    }
    c.update_all({}, {mkcomp("host")}, apps, {});  // 5 fresh each tick (prev all removed)
  }
  auto s = c.get_stats();
  EXPECT_FALSE(s.grew);  // bounded set <= capacity -> no grow
  EXPECT_TRUE(c.validate().empty());
}

TEST(EntityCacheIncremental, OverflowGrowsAndFlags) {
  ThreadSafeEntityCache c(8);
  std::vector<App> apps;
  apps.reserve(64);
  for (int i = 0; i < 64; ++i) {
    apps.push_back(mkapp("n" + std::to_string(i)));
  }
  c.update_all({}, {}, apps, {});
  EXPECT_EQ(c.get_apps().size(), 64u);
  EXPECT_TRUE(c.get_stats().grew);
  EXPECT_TRUE(c.validate().empty());
}

TEST(EntityCacheIncremental, TopicTypesAndNodeMapConditional) {
  ThreadSafeEntityCache c(64);
  c.update_all({}, {}, {mkapp("a")}, {});
  uint64_t g = c.generation();
  c.update_topic_types({{"/t", "std_msgs/msg/String"}});
  EXPECT_GT(c.generation(), g);
  g = c.generation();
  c.update_topic_types({{"/t", "std_msgs/msg/String"}});
  EXPECT_EQ(c.generation(), g);  // identical -> no bump
  EXPECT_EQ(c.get_topic_type("/t"), "std_msgs/msg/String");
}

TEST(EntityCacheFaultSource, RuntimeNodeUsesItsBindingEvenWithABareNamesake) {
  ThreadSafeEntityCache cache;
  auto root = mkapp("camera");
  root.bound_fqn = "/camera";
  auto nested = mkapp("b_left_camera");
  nested.bound_fqn = "/b/left/camera";
  auto component = mkcomp(nested.id);
  component.external = true;
  cache.update_all({}, {component}, {root, nested}, {});

  const auto node = cache.resolve_fault_source("/b/left/camera");
  EXPECT_EQ(node.id, nested.id);
  EXPECT_EQ(node.reporter, SovdEntityType::APP);
  EXPECT_EQ(node.types, std::vector<SovdEntityType>{SovdEntityType::APP});
  EXPECT_EQ(cache.resolve_fault_source("/camera").id, root.id);
  EXPECT_TRUE(cache.resolve_fault_source("/a/camera").id.empty());
  EXPECT_TRUE(cache.resolve_fault_source("b/left/camera").id.empty());
  EXPECT_TRUE(cache.resolve_fault_source("").id.empty());

  const auto bare = cache.resolve_fault_source(component.id);
  EXPECT_EQ(bare.reporter, SovdEntityType::COMPONENT);
  EXPECT_EQ(bare.types, (std::vector<SovdEntityType>{SovdEntityType::COMPONENT, SovdEntityType::APP}));
  EXPECT_EQ(cache.resolve_fault_source("camera").reporter, SovdEntityType::UNKNOWN);
}

TEST(EntityCacheFaultSource, ManifestOnlyUsesMostSpecificBindingAndTracksRefreshes) {
  ThreadSafeEntityCache cache;
  auto sensor = mkapp("engine-temp-sensor");
  sensor.ros_binding = App::RosBinding{"temp_sensor", "/powertrain/engine", ""};
  auto updater = mkapp("updater");
  const std::string node = "/powertrain/engine/temp_sensor";
  const std::string child = node + "/diagnostic_updater";
  updater.bound_fqn = child;
  cache.update_apps({sensor, updater});

  EXPECT_EQ(cache.resolve_fault_source(node).id, sensor.id);
  EXPECT_EQ(cache.resolve_fault_source(child).id, updater.id);
  EXPECT_TRUE(cache.resolve_fault_source(node + "_extra").id.empty());

  cache.update_apps({sensor});
  EXPECT_EQ(cache.resolve_fault_source(child).id, sensor.id);
  sensor.external = true;
  cache.update_apps({sensor});
  EXPECT_TRUE(cache.resolve_fault_source(node).id.empty());
  EXPECT_EQ(cache.resolve_fault_source(sensor.id + "/sub").id, sensor.id);
}

TEST(EntityCacheFaultSource, SharedBindingRequiresALinkToOneOfItsApps) {
  ThreadSafeEntityCache cache;
  const std::string path = "/b/camera";
  auto runtime = mkapp("b_camera");
  runtime.bound_fqn = path;
  auto manifest = mkapp("rear-camera");
  manifest.bound_fqn = path;
  auto other = mkapp("front-camera");
  other.bound_fqn = "/a/camera";
  const std::vector<App> apps{runtime, manifest, other};

  cache.update_all({}, {}, apps, {});
  EXPECT_TRUE(cache.resolve_fault_source(path).id.empty());

  cache.update_all({}, {}, apps, {}, {{path, manifest.id}});
  EXPECT_EQ(cache.resolve_fault_source(path).id, manifest.id);

  // The target of a stale link can still exist under another path.
  cache.update_all({}, {}, apps, {}, {{path, other.id}});
  EXPECT_TRUE(cache.resolve_fault_source(path).id.empty());
  EXPECT_TRUE(cache.resolve_fault_source(path + "/diagnostics").id.empty());
}

TEST(EntityCacheSnapshot, RetainsGraphAndIndexesAfterLiveCacheChanges) {
  ThreadSafeEntityCache cache(64);
  Area area;
  area.id = "area";
  auto component = mkcomp("host");
  component.area = area.id;
  auto app = mkapp("sensor");
  app.topics.publishes = {"/old_reading"};
  app.services = {{"calibrate", "/sensor/calibrate", "std_srvs/srv/Trigger", std::nullopt}};
  Function function;
  function.id = "monitor";
  function.hosts = {app.id};
  auto peer_ids = std::make_shared<PeerIdIndex>();
  cache.update_all({area}, {component}, {app}, {function}, {{"/sensor", app.id}}, peer_ids);
  cache.update_topic_types({{"/old_reading", "std_msgs/msg/String"}});
  const auto generation = cache.generation();
  const auto last_update = cache.get_last_update();

  const auto snapshot = cache.snapshot();
  // Replace the entire graph while retaining a snapshot of the old one.
  cache.update_all({}, {}, {mkapp("replacement")}, {});
  cache.update_topic_types({{"/new_reading", "std_msgs/msg/Float32"}});
  EXPECT_GT(cache.generation(), generation);
  EXPECT_EQ(snapshot->generation(), generation);
  EXPECT_EQ(snapshot->get_last_update(), last_update);
  EXPECT_TRUE(snapshot->validate().empty());
  EXPECT_EQ(snapshot->get_areas().size(), 1u);
  EXPECT_EQ(snapshot->get_components_for_area("area"), std::vector<std::string>{"host"});
  EXPECT_EQ(snapshot->get_apps_for_component("host"), std::vector<std::string>{"sensor"});
  EXPECT_EQ(snapshot->get_apps_for_function("monitor"), std::vector<std::string>{"sensor"});
  EXPECT_EQ(snapshot->resolve_node_to_app("/sensor"), "sensor");
  EXPECT_EQ(snapshot->get_topic_type("/old_reading"), "std_msgs/msg/String");
  EXPECT_EQ(snapshot->get_peer_id_index(), peer_ids);
  EXPECT_FALSE(snapshot->has_app("replacement"));

  auto data = snapshot->get_area_data("area");
  ASSERT_EQ(data.topics.size(), 1u);
  EXPECT_EQ(data.topics.front().name, "/old_reading");
  auto ops = snapshot->get_function_operations("monitor");
  ASSERT_EQ(ops.services.size(), 1u);
  EXPECT_EQ(ops.services.front().full_path, "/sensor/calibrate");
  EXPECT_TRUE(snapshot->find_operation_owner("/sensor/calibrate"));
  EXPECT_FALSE(cache.find_operation_owner("/sensor/calibrate"));
}

TEST(EntityCacheSnapshot, EmptyCache) {
  ThreadSafeEntityCache cache(64);
  const auto snapshot = cache.snapshot();
  EXPECT_EQ(snapshot->generation(), 0u);
  EXPECT_TRUE(snapshot->get_apps().empty());
  EXPECT_TRUE(snapshot->validate().empty());
}

TEST(EntityCacheSnapshot, ConcurrentRefreshesKeepRelationshipsConsistent) {
  ThreadSafeEntityCache cache;
  auto update = [&](const std::string & id) {
    auto app = mkapp("sensor");
    app.component_id = id;
    cache.update_all({}, {mkcomp(id)}, {app}, {});
  };
  update("a");
  std::atomic<bool> start{false};
  std::thread writer([&]() {
    while (!start.load()) {
      std::this_thread::yield();
    }
    for (int i = 0; i < 200; ++i) {
      update(i % 2 == 0 ? "b" : "a");
    }
  });
  start.store(true);
  for (int i = 0; i < 200; ++i) {
    const auto snapshot = cache.snapshot();
    const auto app = snapshot->get_app("sensor");
    // Use non-fatal assertions so the writer is always joined.
    EXPECT_TRUE(app.has_value());
    if (app) {
      EXPECT_TRUE(snapshot->has_component(app->component_id));
      EXPECT_EQ(snapshot->get_apps_for_component(app->component_id), std::vector<std::string>{"sensor"});
    }
    EXPECT_TRUE(snapshot->validate().empty());
  }
  writer.join();
}
