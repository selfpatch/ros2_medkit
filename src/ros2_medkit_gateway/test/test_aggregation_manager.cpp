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

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <httplib.h>
#include <ifaddrs.h>
#include <malloc.h>
#include <netinet/in.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/test_support/refused_port.hpp"

using namespace ros2_medkit_gateway;

// URL of the index-th port that refuses every connection. Each port stays bound and never
// listens for the life of this test binary.
static std::string dead_url(size_t index) {
  static std::mutex mutex;
  static std::deque<test_support::RefusedPort> ports;
  std::lock_guard<std::mutex> lock(mutex);
  while (ports.size() <= index) {
    ports.emplace_back();
  }
  return ports[index].http_url();
}

// =============================================================================
// Helper: build AggregationConfig with unreachable static peers
// =============================================================================

static AggregationConfig make_config(size_t num_peers) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;  // Short timeout for fast test execution

  for (size_t i = 0; i < num_peers; ++i) {
    AggregationConfig::PeerConfig peer;
    peer.url = dead_url(i);
    peer.name = "peer_" + std::to_string(i);
    config.peers.push_back(peer);
  }

  return config;
}

// =============================================================================
// Construction and peer count tests
// =============================================================================

TEST(AggregationManager, adds_static_peers_from_config) {
  auto config = make_config(3);
  AggregationManager manager(config);

  EXPECT_EQ(manager.peer_count(), 3u);
}

TEST(AggregationManager, peer_count_reflects_config) {
  auto config_empty = make_config(0);
  AggregationManager manager_empty(config_empty);
  EXPECT_EQ(manager_empty.peer_count(), 0u);

  auto config_one = make_config(1);
  AggregationManager manager_one(config_one);
  EXPECT_EQ(manager_one.peer_count(), 1u);

  auto config_five = make_config(5);
  AggregationManager manager_five(config_five);
  EXPECT_EQ(manager_five.peer_count(), 5u);
}

// =============================================================================
// Dynamic peer management tests
// =============================================================================

TEST(AggregationManager, add_discovered_peer_increases_count) {
  auto config = make_config(1);
  AggregationManager manager(config);

  EXPECT_EQ(manager.peer_count(), 1u);

  manager.add_discovered_peer("http://192.168.1.50:8081", "discovered_peer");
  EXPECT_EQ(manager.peer_count(), 2u);
}

TEST(AggregationManager, add_discovered_peer_is_idempotent) {
  auto config = make_config(0);
  AggregationManager manager(config);

  manager.add_discovered_peer("http://192.168.1.50:8081", "peer_alpha");
  EXPECT_EQ(manager.peer_count(), 1u);

  // Adding again with same name is a no-op
  manager.add_discovered_peer("http://192.168.1.50:8082", "peer_alpha");
  EXPECT_EQ(manager.peer_count(), 1u);
}

// =============================================================================
// Peer URL validation tests
// =============================================================================

TEST(AggregationManager, rejects_non_http_peer_url) {
  auto config = make_config(0);
  AggregationManager manager(config);

  manager.add_discovered_peer("ftp://192.168.1.50:8081", "ftp_peer");
  EXPECT_EQ(manager.peer_count(), 0u);

  manager.add_discovered_peer("file:///etc/passwd", "file_peer");
  EXPECT_EQ(manager.peer_count(), 0u);

  manager.add_discovered_peer("not-a-url", "bad_peer");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, rejects_cloud_metadata_peer_url) {
  auto config = make_config(0);
  AggregationManager manager(config);

  // AWS metadata endpoint
  manager.add_discovered_peer("http://169.254.169.254/latest/meta-data/", "aws_meta");
  EXPECT_EQ(manager.peer_count(), 0u);

  // GCP metadata endpoint
  manager.add_discovered_peer("http://metadata.google.internal/computeMetadata/v1/", "gcp_meta");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, rejects_loopback_peer_url) {
  auto config = make_config(0);
  AggregationManager manager(config);

  // IPv4 loopback
  manager.add_discovered_peer("http://127.0.0.1:8081", "loopback_v4");
  EXPECT_EQ(manager.peer_count(), 0u);

  manager.add_discovered_peer("http://127.0.0.99:8081", "loopback_v4_2");
  EXPECT_EQ(manager.peer_count(), 0u);

  // localhost
  manager.add_discovered_peer("http://localhost:8081", "loopback_name");
  EXPECT_EQ(manager.peer_count(), 0u);

  // IPv6 loopback
  manager.add_discovered_peer("http://[::1]:8081", "loopback_v6");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, rejects_link_local_peer_url) {
  auto config = make_config(0);
  AggregationManager manager(config);

  // Link-local address (not just the metadata endpoint)
  manager.add_discovered_peer("http://169.254.1.1:8081", "link_local");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, accepts_valid_http_peer_url) {
  auto config = make_config(0);
  AggregationManager manager(config);

  manager.add_discovered_peer("http://192.168.1.50:8081", "valid_peer");
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(AggregationManager, accepts_valid_https_peer_url) {
  auto config = make_config(0);
  AggregationManager manager(config);

  // Use IP address (not hostname) to avoid DNS resolution issues in test environments
  manager.add_discovered_peer("https://10.0.0.1:8443", "secure_peer");
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(AggregationManager, remove_discovered_peer_decreases_count) {
  auto config = make_config(0);
  AggregationManager manager(config);

  // Add discovered peers
  manager.add_discovered_peer("http://192.168.1.10:8081", "disc_peer_0");
  manager.add_discovered_peer("http://192.168.1.11:8081", "disc_peer_1");
  EXPECT_EQ(manager.peer_count(), 2u);

  manager.remove_discovered_peer("disc_peer_0");
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(AggregationManager, remove_nonexistent_peer_is_noop) {
  auto config = make_config(2);
  AggregationManager manager(config);

  manager.remove_discovered_peer("no_such_peer");
  EXPECT_EQ(manager.peer_count(), 2u);
}

TEST(AggregationManager, remove_discovered_peer_does_not_remove_static_peers) {
  // Static peers must never be removed by remove_discovered_peer(), even if
  // the name matches. This prevents mDNS goodbye messages from corrupting
  // the static peer list.
  auto config = make_config(2);  // 2 static peers: peer_0, peer_1
  AggregationManager manager(config);

  EXPECT_EQ(manager.peer_count(), 2u);

  // Attempt to remove a static peer by name
  manager.remove_discovered_peer("peer_0");
  EXPECT_EQ(manager.peer_count(), 2u);  // Static peer should survive

  manager.remove_discovered_peer("peer_1");
  EXPECT_EQ(manager.peer_count(), 2u);  // Still 2 static peers

  // Add a discovered peer and verify it CAN be removed
  manager.add_discovered_peer("http://192.168.1.50:8081", "dynamic_peer");
  EXPECT_EQ(manager.peer_count(), 3u);

  manager.remove_discovered_peer("dynamic_peer");
  EXPECT_EQ(manager.peer_count(), 2u);  // Only the 2 static peers remain
}

namespace {

// Heap in use, summed over every malloc arena. mallinfo2 needs glibc 2.33;
// older glibc, as in the Pixi sysroot, has only mallinfo with int fields.
size_t heap_in_use() {
#if __GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 33)
  const struct mallinfo2 info = mallinfo2();
  return info.uordblks + info.hblkhd;
#else
  const struct mallinfo info = mallinfo();
  return static_cast<size_t>(static_cast<unsigned int>(info.uordblks)) +
         static_cast<size_t>(static_cast<unsigned int>(info.hblkhd));
#endif
}

std::string peer_name_of_length(size_t length, size_t index) {
  const std::string digits = std::to_string(index);
  return "p" + std::string(length - 1 - digits.size(), '0') + digits;
}

}  // namespace

// A cycle is an mDNS announcement of a peer and its goodbye, under a name not
// seen before. Past the slot limit a new name takes the slot of the name before
// it, so the cycles hold no heap. 191 characters is the longest label the mDNS
// parser accepts.
TEST(AggregationManagerDiscoveredPlace, fresh_names_past_the_slot_limit_hold_no_heap) {
  constexpr size_t kSlots = 64;
  constexpr size_t kCycles = 20000;
  constexpr size_t kNameLength = 191;
  const std::string url = "http://192.168.1.50:8081";
  auto config = make_config(0);
  config.max_discovered_peers = 8;
  config.max_discovered_peer_slots = kSlots;
  AggregationManager manager(config);
  size_t next = 0;
  const auto cycle = [&] {
    const std::string name = peer_name_of_length(kNameLength, next++);
    manager.add_discovered_peer(url, name);
    manager.remove_discovered_peer(name);
  };
  // Fills every slot and cycles past them, so the heap the measured cycles reuse is in place.
  for (size_t i = 0; i < 2 * kSlots; ++i) {
    cycle();
  }
  const size_t before = heap_in_use();
  for (size_t i = 0; i < kCycles; ++i) {
    cycle();
  }
  const size_t after = heap_in_use();
  EXPECT_EQ(manager.peer_count(), 0u);
  const double per_cycle = (static_cast<double>(after) - static_cast<double>(before)) / kCycles;
  EXPECT_LT(per_cycle, 1.0) << "bytes held per cycle";
}

// =============================================================================
// Health monitoring tests
// =============================================================================

TEST(AggregationManager, healthy_peer_count_zero_when_all_unreachable) {
  auto config = make_config(3);
  AggregationManager manager(config);

  // Peers start unhealthy (never checked)
  EXPECT_EQ(manager.healthy_peer_count(), 0u);

  // After health check, they should still be unhealthy (unreachable)
  manager.check_all_health();
  EXPECT_EQ(manager.healthy_peer_count(), 0u);
}

// =============================================================================
// Fan-out tests
// =============================================================================

// @verifies REQ_INTEROP_003
TEST(AggregationManager, fan_out_returns_partial_when_peers_unreachable) {
  auto config = make_config(2);
  AggregationManager manager(config);

  // No peer is healthy. None is asked, and each is a failed peer.
  auto result = manager.fan_out_get("/api/v1/components", "");

  EXPECT_TRUE(result.merged_items.is_array());
  EXPECT_TRUE(result.merged_items.empty());
  EXPECT_TRUE(result.is_partial);
  EXPECT_EQ(result.failed_peers, (std::vector<std::string>{"peer_0", "peer_1"}));
  ASSERT_EQ(result.peer_failures.size(), 2u);
  EXPECT_EQ(result.peer_failures[0].reason, "unreachable");
  EXPECT_EQ(result.peer_failures[1].reason, "unreachable");
}

TEST(AggregationManager, fan_out_returns_empty_array_with_no_peers) {
  auto config = make_config(0);
  AggregationManager manager(config);

  auto result = manager.fan_out_get("/api/v1/apps", "Bearer token123");

  EXPECT_TRUE(result.merged_items.is_array());
  EXPECT_TRUE(result.merged_items.empty());
  EXPECT_FALSE(result.is_partial);
  EXPECT_TRUE(result.failed_peers.empty());
}

// =============================================================================
// Forward request tests
// =============================================================================

// @verifies REQ_INTEROP_003
TEST(AggregationManager, forward_returns_502_for_unknown_peer) {
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/components/abc/data";
  httplib::Response res;

  manager.forward_request("nonexistent_peer", req, res);

  EXPECT_EQ(res.status, 502);

  auto body = nlohmann::json::parse(res.body, nullptr, false);
  ASSERT_FALSE(body.is_discarded());
  EXPECT_EQ(body["error_code"], "vendor-error");
  EXPECT_EQ(body["vendor_code"], "x-medkit-peer-unavailable");
  EXPECT_TRUE(body["message"].get<std::string>().find("nonexistent_peer") != std::string::npos);
}

TEST(AggregationManager, forward_returns_502_for_unreachable_peer) {
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/components/abc/data";
  httplib::Response res;

  // peer_0 exists but is unreachable
  manager.forward_request("peer_0", req, res);

  EXPECT_EQ(res.status, 502);
}

// =============================================================================
// Peer status tests
// =============================================================================

TEST(AggregationManager, get_peer_status_includes_all_peers) {
  auto config = make_config(3);
  AggregationManager manager(config);

  auto status = manager.get_peer_status();

  ASSERT_TRUE(status.is_array());
  ASSERT_EQ(status.size(), 3u);

  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(status[i]["name"], "peer_" + std::to_string(i));
    EXPECT_TRUE(status[i].contains("url"));
    EXPECT_EQ(status[i]["status"], "offline");
  }
}

TEST(AggregationManager, get_peer_status_empty_when_no_peers) {
  auto config = make_config(0);
  AggregationManager manager(config);

  auto status = manager.get_peer_status();

  ASSERT_TRUE(status.is_array());
  EXPECT_TRUE(status.empty());
}

// =============================================================================
// Routing table tests
// =============================================================================

TEST(AggregationManager, peer_targets_cover_routed_and_merged_entities) {
  // Nothing contributed by a peer - the entity is "local-only".
  Component local;
  local.id = "anything";
  local.contributors = {"local"};
  EXPECT_TRUE(peer_targets_of(local).empty());

  // Routed leaf: the merge names the peer it is forwarded to among the
  // entity's contributors. Merged / hierarchical: no routing entry, but the
  // peers are contributors all the same. Without this signal the fan-out gate
  // would treat aggregated Areas/Functions/parent Components as local-only.
  Component leaf;
  leaf.id = "remote_leaf";
  leaf.source = "peer:peer_x";
  leaf.contributors = {"peer:peer_x"};
  leaf.routed_to = "peer_x";
  Area merged_area;
  merged_area.id = "merged_area";
  merged_area.contributors = {"local", "peer:peer_a", "peer:peer_b"};
  Component parent;
  parent.id = "hierarchical_parent";
  parent.contributors = {"local", "peer:peer_b"};
  EXPECT_EQ(peer_targets_of(leaf), (std::vector<PeerTarget>{{"peer_x", "remote_leaf"}}));
  EXPECT_EQ(peer_targets_of(merged_area),
            (std::vector<PeerTarget>{{"peer_a", "merged_area"}, {"peer_b", "merged_area"}}));
  EXPECT_EQ(peer_targets_of(parent), (std::vector<PeerTarget>{{"peer_b", "hierarchical_parent"}}));

  // Only what the entity carries counts: the routing table is keyed by id
  // and cannot tell which entity the id belongs to, nor which merge it came
  // from.
  auto config = make_config(0);
  AggregationManager manager(config);
  EXPECT_TRUE(peer_targets_of(local).empty());
  EXPECT_FALSE(manager.find_owning_peer(local).has_value());
  EXPECT_EQ(manager.find_owning_peer(leaf), std::optional<std::string>("peer_x"));
}

TEST(AggregationManager, peer_targets_read_the_entity_not_its_id) {
  // Routed leaf: the peer it is forwarded to comes from its contributors.
  // Merged (not in routing table): every contributing peer, in order.
  App routed;
  routed.id = "routed_leaf";
  routed.source = "peer:peer_x";
  routed.contributors = {"peer:peer_x"};
  Function merged;
  merged.id = "merged";
  merged.contributors = {"local", "peer:peer_a", "peer:peer_b"};
  EXPECT_EQ(peer_targets_of(routed), (std::vector<PeerTarget>{{"peer_x", "routed_leaf"}}));
  auto merged_peers = peer_targets_of(merged);
  ASSERT_EQ(merged_peers.size(), 2u);
  EXPECT_EQ(merged_peers[0].peer, "peer_a");
  EXPECT_EQ(merged_peers[1].peer, "peer_b");

  // Another entity sharing the id carries its own contributors: a local-only
  // Area named like the merged Function has no peer to ask.
  Area same_id;
  same_id.id = "merged";
  same_id.contributors = {"local"};
  EXPECT_TRUE(peer_targets_of(same_id).empty());

  // An entity the merge renamed is known to its peer by the id it was renamed
  // from, and only to that peer.
  App renamed;
  renamed.id = "peer_x__shared";
  renamed.original_id = "shared";
  renamed.source = "peer:peer_x";
  renamed.contributors = {"peer:peer_x"};
  EXPECT_EQ(peer_targets_of(renamed), (std::vector<PeerTarget>{{"peer_x", "shared"}}));
}

TEST(AggregationManager, served_member_id_reads_a_peers_own_name_through_the_recorded_rename) {
  ThreadSafeEntityCache cache;
  auto app = [](const std::string & id, const std::string & original_id, const std::string & peer) {
    App a;
    a.id = id;
    a.original_id = original_id;
    a.source = "peer:" + peer;
    a.contributors = {"peer:" + peer};
    return a;
  };
  // The cache publishes what the merge renamed and dropped with the entities.
  auto publish = [&cache](std::vector<App> apps, const std::unordered_map<std::string, PeerDrops> & drops = {}) {
    auto index = std::make_shared<const PeerIdIndex>(make_peer_id_index({}, {}, apps, {}, drops));
    cache.update_all({}, {}, std::move(apps), {}, {}, index);
  };

  // A member nothing collided with keeps the name its peer uses.
  publish({app("pressure_sensor", "", "peer_a")});
  EXPECT_EQ(served_member_id(cache.get_peer_id_index(), "peer_a", "pressure_sensor"),
            std::optional<std::string>("pressure_sensor"));

  // A member whose id collided is merged under the prefixed id, and that is
  // the only name that addresses it here.
  publish({app("peer_a__shared_sensor", "shared_sensor", "peer_a")});
  EXPECT_EQ(served_member_id(cache.get_peer_id_index(), "peer_a", "shared_sensor"),
            std::optional<std::string>("peer_a__shared_sensor"));

  // Only a recorded rename is reversed. Another peer can own an entity whose id
  // reads like this peer's prefix - here peer_b owns one literally called
  // `peer_a__shared_sensor` - and peer_a can own one itself that was never
  // renamed; neither re-addresses peer_a's own uncollided `shared_sensor`,
  // which peer_a declares alongside.
  publish({app("peer_a__shared_sensor", "", "peer_b"), app("shared_sensor", "", "peer_a")});
  EXPECT_EQ(served_member_id(cache.get_peer_id_index(), "peer_a", "shared_sensor"),
            std::optional<std::string>("shared_sensor"));
  publish({app("peer_a__shared_sensor", "", "peer_a"), app("shared_sensor", "", "peer_a")});
  EXPECT_EQ(served_member_id(cache.get_peer_id_index(), "peer_a", "shared_sensor"),
            std::optional<std::string>("shared_sensor"));

  // A member the merge dropped is served under no id: its own names the local
  // entity that took its place.
  PeerDrops dropped;
  dropped.apps = {"shared_sensor"};
  publish({}, {{"peer_a", dropped}});
  EXPECT_FALSE(served_member_id(cache.get_peer_id_index(), "peer_a", "shared_sensor").has_value());

  // An empty half names nothing to look up.
  EXPECT_EQ(served_member_id(cache.get_peer_id_index(), "", "shared_sensor"),
            std::optional<std::string>("shared_sensor"));
  EXPECT_EQ(served_member_id(cache.get_peer_id_index(), "peer_a", ""), std::optional<std::string>(""));
}

TEST(PeerIds, served_entity_id_follows_what_the_merge_did_to_the_id) {
  ThreadSafeEntityCache cache;
  auto entity = [](auto e, const std::string & id, const std::string & original_id, const std::string & peer) {
    e.id = id;
    e.original_id = original_id;
    e.source = "peer:" + peer;
    e.contributors = {"peer:" + peer};
    return e;
  };
  auto publish = [&cache](std::vector<Component> components, std::vector<App> apps,
                          const std::unordered_map<std::string, PeerDrops> & drops = {}) {
    auto index = std::make_shared<const PeerIdIndex>(make_peer_id_index({}, components, apps, {}, drops));
    cache.update_all({}, std::move(components), std::move(apps), {}, {}, index);
  };
  auto served = [&cache](SovdEntityType type, const std::string & peer, const std::string & id) {
    return served_entity_id(cache.get_peer_id_index(), type, peer, id);
  };

  // Nothing published yet: every ID is taken as it is.
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", "sensor"), std::optional<std::string>("sensor"));

  // Admitted under the peer's own ID.
  publish({}, {entity(App{}, "sensor", "", "peer_a")});
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", "sensor"), std::optional<std::string>("sensor"));

  // Renamed: the prefixed ID is the one served here.
  publish({}, {entity(App{}, "peer_a__shared", "shared", "peer_a")});
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", "shared"), std::optional<std::string>("peer_a__shared"));
  // The rename is of the peer that was renamed; another peer never declared the ID.
  EXPECT_FALSE(served(SovdEntityType::APP, "peer_b", "shared").has_value());

  // A rename recorded for an App does not apply to a Component or a Function of the same ID.
  EXPECT_FALSE(served(SovdEntityType::COMPONENT, "peer_a", "shared").has_value());
  EXPECT_FALSE(served(SovdEntityType::FUNCTION, "peer_a", "shared").has_value());
  EXPECT_FALSE(served(SovdEntityType::AREA, "peer_a", "shared").has_value());
  publish({entity(Component{}, "peer_a__ecu", "ecu", "peer_a")}, {entity(App{}, "ecu", "", "peer_a")});
  EXPECT_EQ(served(SovdEntityType::COMPONENT, "peer_a", "ecu"), std::optional<std::string>("peer_a__ecu"));
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", "ecu"), std::optional<std::string>("ecu"));

  // Dropped: no ID names the entity here, and a drop is of one type only.
  PeerDrops dropped;
  dropped.apps = {"gone"};
  publish({entity(Component{}, "gone", "", "peer_a")}, {}, {{"peer_a", dropped}});
  EXPECT_FALSE(served(SovdEntityType::APP, "peer_a", "gone").has_value());
  EXPECT_EQ(served(SovdEntityType::COMPONENT, "peer_a", "gone"), std::optional<std::string>("gone"));
  EXPECT_FALSE(served(SovdEntityType::APP, "peer_b", "gone").has_value());

  // Only a recorded rename is reversed: an ID that reads like the peer's prefix is left alone,
  // whoever owns it.
  publish({}, {entity(App{}, "peer_a__x", "", "peer_a"), entity(App{}, "x", "", "peer_a"),
               entity(App{}, "peer_a__y", "", "peer_b")});
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", "peer_a__x"), std::optional<std::string>("peer_a__x"));
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", "x"), std::optional<std::string>("x"));
  EXPECT_EQ(served(SovdEntityType::APP, "peer_b", "peer_a__y"), std::optional<std::string>("peer_a__y"));

  // An empty peer or ID names nothing to look up.
  EXPECT_EQ(served(SovdEntityType::APP, "", "sensor"), std::optional<std::string>("sensor"));
  EXPECT_EQ(served(SovdEntityType::APP, "peer_a", ""), std::optional<std::string>(""));

  // An ID the peer never declared names whatever holds it here: a type without IDs of its own,
  // a peer the merge recorded nothing for, and an ID of a peer that declared other IDs.
  EXPECT_FALSE(served(SovdEntityType::UNKNOWN, "peer_a", "sensor").has_value());
  EXPECT_FALSE(served(SovdEntityType::APP, "peer_z", "sensor").has_value());
  EXPECT_FALSE(served(SovdEntityType::APP, "peer_a", "admin").has_value());
}

TEST(PeerIds, is_discovery_route_accepts_entity_details_and_relationship_collections_only) {
  // Details of each collection, as the callers pass them (with the API prefix) and without it.
  for (const char * collection : {"areas", "components", "apps", "functions"}) {
    EXPECT_TRUE(is_discovery_route(std::string("/api/v1/") + collection + "/x")) << collection;
    EXPECT_TRUE(is_discovery_route(std::string("/") + collection + "/x")) << collection;
    EXPECT_TRUE(is_discovery_route(std::string("/api/v1/") + collection + "/x?view=full")) << collection;
  }

  // Every relationship collection, under the entity it belongs to.
  const std::vector<std::pair<std::string, std::vector<std::string>>> relationships = {
      {"areas", {"subareas", "components", "contains"}},
      {"components", {"subcomponents", "hosts", "depends-on"}},
      {"apps", {"depends-on", "is-located-on", "belongs-to"}},
      {"functions", {"hosts"}},
  };
  for (const auto & [collection, relations] : relationships) {
    for (const auto & relation : relations) {
      std::string path = "/api/v1/";
      path.append(collection).append("/x/").append(relation);
      EXPECT_TRUE(is_discovery_route(path)) << path;
      EXPECT_TRUE(is_discovery_route(path + "?limit=1")) << path;
    }
  }

  // Resources of an entity are not discovery.
  for (const char * resource : {"data", "operations", "faults", "configurations", "logs", "bulk-data", "triggers",
                                "cyclic-subscriptions", "scripts", "data/temperature", "faults/F1"}) {
    for (const char * collection : {"areas", "components", "apps", "functions"}) {
      const std::string path = std::string("/api/v1/") + collection + "/x/" + resource;
      EXPECT_FALSE(is_discovery_route(path)) << path;
    }
  }
  // The one trailing slash every route accepts is not part of the route.
  EXPECT_TRUE(is_discovery_route("/api/v1/apps/x/"));
  EXPECT_TRUE(is_discovery_route("/api/v1/apps/x/?view=full"));
  EXPECT_TRUE(is_discovery_route("/api/v1/apps/x/depends-on/"));
  EXPECT_TRUE(is_discovery_route("/api/v1/areas/x/subareas/?limit=1"));
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/x/data/"));
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/x//"));
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/x/depends-on//"));
  // A relationship name in the query does not make a resource a relationship.
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/x/data?q=hosts"));

  // Not an entity route: the collection list, an empty ID, a path one level too deep, an unknown
  // collection, a relationship that is not one, and degenerate input.
  EXPECT_FALSE(is_discovery_route("/api/v1/apps"));
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/"));
  EXPECT_FALSE(is_discovery_route("/api/v1/areas/x/subareas/y"));
  EXPECT_FALSE(is_discovery_route("/api/v1/areas/x/subareas/y/data"));
  EXPECT_FALSE(is_discovery_route("/api/v1/areas/x/hosts/y"));
  EXPECT_FALSE(is_discovery_route("/api/v1/widgets/x"));
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/x/widgets"));
  EXPECT_FALSE(is_discovery_route("/api/v1/health"));
  EXPECT_FALSE(is_discovery_route("/api/v1"));
  EXPECT_FALSE(is_discovery_route("apps/x"));
  EXPECT_FALSE(is_discovery_route(""));
  EXPECT_FALSE(is_discovery_route("/"));
}

namespace {

/// An App `peer` contributes, served here as `id`; renamed from `original_id` when that is set.
App peer_app(const std::string & id, const std::string & original_id, const std::string & peer,
             const std::string & name = "") {
  App app;
  app.id = id;
  app.name = name.empty() ? id : name;
  app.original_id = original_id;
  app.source = "peer:" + peer;
  app.contributors = {"peer:" + peer};
  return app;
}

/// The index a refresh publishes with `apps` and the merge's `drops`.
std::shared_ptr<const PeerIdIndex> index_of(const std::vector<App> & apps,
                                            const std::unordered_map<std::string, PeerDrops> & drops = {}) {
  return std::make_shared<const PeerIdIndex>(make_peer_id_index({}, {}, apps, {}, drops));
}

std::optional<std::string> some(const std::string & text) {
  return text;
}

constexpr const char * kPeerUrl = "http://127.0.0.1:9000";

}  // namespace

TEST(PeerIds, rewrite_to_served_ids_removes_references_the_peer_never_declared) {
  const auto index = index_of({peer_app("sensor", "", "peer_a"), peer_app("peer_a__shared", "shared", "peer_a")});
  auto body = nlohmann::json::parse(R"({
    "id": "sensor", "name": "sensor", "type": "app",
    "_links": {"self": "/api/v1/apps/sensor", "admin": "/api/v1/apps/admin", "shared": "/api/v1/apps/shared/data"},
    "x-medkit": {"component_id": "ecu", "hosts": ["sensor", "admin"]}
  })");
  ASSERT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerUrl, index), ServedIdRewrite::kRewritten);
  // Through this gateway `admin` and `ecu` name local entities: the peer declared neither.
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/sensor");
  EXPECT_FALSE(body["_links"].contains("admin")) << body.dump();
  EXPECT_EQ(body["_links"]["shared"], "/api/v1/apps/peer_a__shared/data");
  EXPECT_FALSE(body["x-medkit"].contains("component_id")) << body.dump();
  EXPECT_EQ(body["x-medkit"]["hosts"], nlohmann::json::array({"sensor"}));

  // Before any index is published, every ID is taken as it is.
  auto unindexed =
      nlohmann::json::parse(R"({"id": "sensor", "type": "app", "_links": {"admin": "/api/v1/apps/admin"}})");
  EXPECT_EQ(rewrite_to_served_ids(unindexed, "peer_a", kPeerUrl, nullptr), ServedIdRewrite::kUnchanged);
  EXPECT_EQ(unindexed["_links"]["admin"], "/api/v1/apps/admin");
}

TEST(PeerIds, served_entity_uri_names_the_entity_of_a_location_as_it_is_served_here) {
  PeerDrops drops;
  drops.apps = {"dropped"};
  const auto index = index_of({peer_app("camera_driver", "", "peer_a"), peer_app("peer_a__shared", "shared", "peer_a")},
                              {{"peer_a", drops}});
  const auto served = [&index](const std::string & uri) {
    return served_entity_uri(index, "peer_a", kPeerUrl, uri);
  };
  EXPECT_EQ(served("/api/v1/apps/shared/operations/op/executions/e1"),
            some("/api/v1/apps/peer_a__shared/operations/op/executions/e1"));
  EXPECT_EQ(served("/api/v1/apps/shared/locks?owner=/apps/x"), some("/api/v1/apps/peer_a__shared/locks?owner=/apps/x"));
  EXPECT_EQ(served("/api/v1/apps/camera_driver/locks/l1"), some("/api/v1/apps/camera_driver/locks/l1"));
  // A dropped entity, or one the peer never declared, has no address here.
  EXPECT_FALSE(served("/api/v1/apps/dropped/locks/l1").has_value());
  EXPECT_FALSE(served("/api/v1/apps/admin/locks/l1").has_value());
  // The ID is read percent-decoded and written back decoded.
  EXPECT_EQ(served("/api/v1/apps/camera%5Fdriver/locks/l1"), some("/api/v1/apps/camera_driver/locks/l1"));
  EXPECT_EQ(served("/api/v1/apps/%73hared/locks/l1"), some("/api/v1/apps/peer_a__shared/locks/l1"));
  // An escape that decodes to no valid entity ID, and a malformed one, name nothing.
  EXPECT_FALSE(served("/api/v1/apps/camera%2Fdriver/locks/l1").has_value());
  EXPECT_FALSE(served("/api/v1/apps/camera%5/locks/l1").has_value());
  EXPECT_FALSE(served("/api/v1/apps/camera%zzdriver/locks/l1").has_value());
  // A URI that names no entity is passed on as sent.
  EXPECT_EQ(served("/api/v1/updates/u1/status"), some("/api/v1/updates/u1/status"));
  EXPECT_EQ(served_entity_uri(index, "", kPeerUrl, "/api/v1/apps/admin"), some("/api/v1/apps/admin"));
}

TEST(PeerIds, an_absolute_entity_uri_is_the_peers_only_on_its_origin_and_is_served_as_a_path) {
  const auto index =
      index_of({peer_app("camera_driver", "", "peer_a"), peer_app("peer_a__shared", "shared", "peer_a")});
  const auto served = [&index](const std::string & peer_url, const std::string & uri) {
    return served_entity_uri(index, "peer_a", peer_url, uri);
  };
  EXPECT_EQ(served(kPeerUrl, "http://127.0.0.1:9000/api/v1/apps/shared/x?q=1"),
            some("/api/v1/apps/peer_a__shared/x?q=1"));
  EXPECT_EQ(served(kPeerUrl, "http://127.0.0.1:9000/api/v1/apps/camera_driver/x"),
            some("/api/v1/apps/camera_driver/x"));
  EXPECT_EQ(served(kPeerUrl, "HTTP://127.0.0.1:09000/api/v1/apps/shared"), some("/api/v1/apps/peer_a__shared"));
  EXPECT_EQ(served("http://peer.local", "http://PEER.local:80/api/v1/apps/shared"),
            some("/api/v1/apps/peer_a__shared"));
  EXPECT_EQ(served("https://peer.local:443/", "https://peer.local/api/v1/apps/shared"),
            some("/api/v1/apps/peer_a__shared"));
  EXPECT_EQ(served("http://[::1]:9000", "http://[::1]:9000/api/v1/apps/shared"), some("/api/v1/apps/peer_a__shared"));
  // On another port, scheme or host, behind a user, or past the API root of the
  // path, an absolute URI is a link elsewhere and is left as sent, even when
  // its path names an ID the peer never declared.
  for (const std::string other :
       {"http://127.0.0.1:9001/api/v1/apps/admin", "https://127.0.0.1:9000/api/v1/apps/admin",
        "https://vendor.example/api/v1/components/ecu/manual", "http://user@127.0.0.1:9000/api/v1/apps/admin",
        "http://127.0.0.1:9000/docs/api/v1/apps/admin", "ftp://127.0.0.1:9000/api/v1/apps/admin"}) {
    EXPECT_EQ(served(kPeerUrl, other), some(other)) << other;
  }
  // With no base URL for the peer, no absolute URI is its own.
  EXPECT_EQ(served("", "http://127.0.0.1:9000/api/v1/apps/admin"), some("http://127.0.0.1:9000/api/v1/apps/admin"));

  // The walk over a discovery response reads every string the same way.
  auto body = nlohmann::json::parse(R"({
    "id": "camera_driver", "type": "app",
    "description": "https://vendor.example/api/v1/apps/admin/manual",
    "_links": {"self": "http://127.0.0.1:9000/api/v1/apps/camera_driver", "shared": "http://127.0.0.1:9000/api/v1/apps/shared"}
  })");
  ASSERT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerUrl, index), ServedIdRewrite::kRewritten);
  EXPECT_EQ(body["description"], "https://vendor.example/api/v1/apps/admin/manual");
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/camera_driver");
  EXPECT_EQ(body["_links"]["shared"], "/api/v1/apps/peer_a__shared");
}

TEST(PeerIds, a_rewrite_that_would_grow_past_the_bound_is_not_made) {
  // A renamed App whose served name, and in the second index ID, is 1 MB:
  // every object that names it grows by about that much.
  constexpr size_t kLong = 1024 * 1024;
  constexpr size_t kFits = kMaxServedIdRewriteGrowth / kLong - 1;
  constexpr size_t kPast = kMaxServedIdRewriteGrowth / kLong + 1;
  const auto by_name = index_of({peer_app("peer_a__shared", "shared", "peer_a", std::string(kLong, 'n'))});
  const auto naming = [](size_t objects) {
    nlohmann::json items = nlohmann::json::array();
    for (size_t i = 0; i < objects; ++i) {
      items.push_back({{"id", "shared"}, {"type", "app"}, {"name", "x"}});
    }
    return nlohmann::json{{"items", items}};
  };
  auto fits = naming(kFits);
  EXPECT_EQ(rewrite_to_served_ids(fits, "peer_a", kPeerUrl, by_name), ServedIdRewrite::kRewritten);
  EXPECT_EQ(fits["items"][kFits - 1]["name"].get_ref<const std::string &>().size(), kLong);
  auto past = naming(kPast);
  EXPECT_EQ(rewrite_to_served_ids(past, "peer_a", kPeerUrl, by_name), ServedIdRewrite::kTooLarge);

  // A resource answer is charged the same way, per field it rewrites.
  const auto by_id = index_of({peer_app("peer_a__" + std::string(kLong, 'i'), "shared", "peer_a")});
  const auto entity_ids = [](size_t items) {
    nlohmann::json list = nlohmann::json::array();
    for (size_t i = 0; i < items; ++i) {
      list.push_back({{"id", "t" + std::to_string(i)}, {"x-medkit", {{"entity_id", "shared"}}}});
    }
    return nlohmann::json{{"items", list}};
  };
  auto answer_fits = entity_ids(kFits);
  EXPECT_EQ(rewrite_resource_to_served_ids(answer_fits, "/api/v1/apps/shared/data", 200, "peer_a", kPeerUrl, by_id),
            ServedIdRewrite::kRewritten);
  auto answer_past = entity_ids(kPast);
  EXPECT_EQ(rewrite_resource_to_served_ids(answer_past, "/api/v1/apps/shared/data", 200, "peer_a", kPeerUrl, by_id),
            ServedIdRewrite::kTooLarge);
}

TEST(PeerIds, served_member_qualified_id_names_the_member_half_as_it_is_served_here) {
  PeerDrops drops;
  drops.apps = {"dropped"};
  const auto index = index_of({peer_app("calibration", "", "peer_a"), peer_app("peer_a__shared", "shared", "peer_a")},
                              {{"peer_a", drops}});
  const auto qualified = [&index](const std::string & id) {
    return served_member_qualified_id(index, "peer_a", id);
  };
  EXPECT_EQ(qualified("shared:gain"), some("peer_a__shared:gain"));
  EXPECT_EQ(qualified("calibration:gain"), some("calibration:gain"));
  // Split at the first colon: the rest is the item's own name.
  EXPECT_EQ(qualified("shared:qos:depth"), some("peer_a__shared:qos:depth"));
  // A member the merge dropped, or one the peer never declared, addresses nothing here.
  EXPECT_FALSE(qualified("dropped:gain").has_value());
  EXPECT_FALSE(qualified("admin:gain").has_value());
  // No member half: a bare name, and a colon after text that is no entity ID.
  EXPECT_EQ(qualified("gain"), some("gain"));
  EXPECT_EQ(qualified("ns.a:b"), some("ns.a:b"));
  EXPECT_EQ(served_member_qualified_id(index, "", "shared:gain"), some("shared:gain"));
}

TEST(AggregationManager, peer_targets_skip_contributors_that_name_no_peer) {
  Area area;
  area.id = "with_peers";
  // A "peer:" entry with no name is a caller bug or a stale placeholder: it
  // names no peer to ask. A peer listed twice is asked once.
  area.contributors = {"local", "peer:", "peer:peer_a", "peer:peer_a"};
  EXPECT_EQ(peer_targets_of(area), (std::vector<PeerTarget>{{"peer_a", "with_peers"}}));
}

// =============================================================================
// get_peer_url tests
// =============================================================================

TEST(AggregationManager, get_peer_url_returns_url_for_known_peer) {
  auto config = make_config(2);
  AggregationManager manager(config);

  std::string url = manager.get_peer_url("peer_0");
  EXPECT_EQ(url, dead_url(0));

  std::string url1 = manager.get_peer_url("peer_1");
  EXPECT_EQ(url1, dead_url(1));
}

TEST(AggregationManager, get_peer_url_returns_empty_for_unknown_peer) {
  auto config = make_config(1);
  AggregationManager manager(config);

  std::string url = manager.get_peer_url("no_such_peer");
  EXPECT_TRUE(url.empty());
}

// =============================================================================
// Prefix stripping tests (forward_request)
// =============================================================================

// @verifies REQ_INTEROP_003
TEST(AggregationManager, forward_sends_a_peer_prefixed_path_as_given) {
  // The path is not rewritten here: a caller forwarding a request for an entity
  // renamed on collision (e.g., peer_0__camera_driver) names it by the id the
  // peer knows it by, from the rename recorded on the entity. A path that still
  // carries the prefix is sent as it is, because it can be a peer's own id.
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  // Path contains peer_0__ prefix due to collision renaming
  req.path = "/api/v1/apps/peer_0__camera_driver/data";
  httplib::Response res;

  // The peer is unreachable, so we get 502. We verify the forward completes
  // without crashing and returns 502 (peer unreachable).
  manager.forward_request("peer_0", req, res);

  // The peer is unreachable, so we get 502 (not a routing error like 404)
  EXPECT_EQ(res.status, 502);
}

TEST(AggregationManager, forward_preserves_path_without_prefix) {
  // When the entity ID does not contain the peer prefix, the path
  // should be forwarded unchanged.
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/camera_driver/data";
  httplib::Response res;

  manager.forward_request("peer_0", req, res);

  // Peer unreachable -> 502
  EXPECT_EQ(res.status, 502);
}

TEST(AggregationManager, forward_to_the_peer_a_path_prefix_names_sends_it_as_given) {
  // Forwarding to the peer whose name the entity id starts with does not
  // strip it either: whether `peer_1__` is a rename is recorded on the entity,
  // not spelled in the path.
  auto config = make_config(2);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  // Entity has peer_1__ prefix, forwarded to peer_1
  req.path = "/api/v1/components/peer_1__lidar_sensor/data";
  httplib::Response res;

  manager.forward_request("peer_1", req, res);
  EXPECT_EQ(res.status, 502);
}

// =============================================================================
// Static peer scheme validation tests
// =============================================================================

TEST(AggregationManager, rejects_non_http_static_peer) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;

  AggregationConfig::PeerConfig ftp_peer;
  ftp_peer.url = "ftp://192.168.1.50:8081";
  ftp_peer.name = "ftp_peer";
  config.peers.push_back(ftp_peer);

  AggregationConfig::PeerConfig file_peer;
  file_peer.url = "file:///etc/passwd";
  file_peer.name = "file_peer";
  config.peers.push_back(file_peer);

  AggregationConfig::PeerConfig valid_peer;
  valid_peer.url = "http://192.168.1.10:8080";
  valid_peer.name = "valid_peer";
  config.peers.push_back(valid_peer);

  AggregationManager manager(config);

  // Only the valid HTTP peer should have been added
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(AggregationManager, accepts_localhost_for_static_peer) {
  // Static peers allow localhost (unlike mDNS-discovered peers)
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;

  AggregationConfig::PeerConfig localhost_peer;
  localhost_peer.url = "http://localhost:8081";
  localhost_peer.name = "local_peer";
  config.peers.push_back(localhost_peer);

  AggregationConfig::PeerConfig loopback_peer;
  loopback_peer.url = "http://127.0.0.1:8082";
  loopback_peer.name = "loopback_peer";
  config.peers.push_back(loopback_peer);

  AggregationManager manager(config);

  // Both should be accepted for static config
  EXPECT_EQ(manager.peer_count(), 2u);
}

// =============================================================================
// TLS enforcement tests (require_tls)
// =============================================================================

TEST(AggregationManager, require_tls_rejects_http_static_peers) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  config.require_tls = true;

  AggregationConfig::PeerConfig http_peer;
  http_peer.url = "http://192.168.1.10:8080";
  http_peer.name = "insecure_peer";
  config.peers.push_back(http_peer);

  AggregationConfig::PeerConfig https_peer;
  https_peer.url = "https://192.168.1.11:8443";
  https_peer.name = "secure_peer";
  config.peers.push_back(https_peer);

  AggregationManager manager(config);

  // Only the HTTPS peer should be accepted
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(AggregationManager, require_tls_rejects_http_discovered_peers) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  config.require_tls = true;

  AggregationManager manager(config);

  // http:// should be rejected
  manager.add_discovered_peer("http://192.168.1.50:8081", "http_peer");
  EXPECT_EQ(manager.peer_count(), 0u);

  // https:// should be accepted
  manager.add_discovered_peer("https://192.168.1.51:8443", "https_peer");
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(AggregationManager, require_tls_false_accepts_http_peers) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  config.require_tls = false;

  AggregationConfig::PeerConfig http_peer;
  http_peer.url = "http://192.168.1.10:8080";
  http_peer.name = "http_peer";
  config.peers.push_back(http_peer);

  AggregationManager manager(config);

  EXPECT_EQ(manager.peer_count(), 1u);
}

// =============================================================================
// forward_auth config tests
// =============================================================================

TEST(AggregationManager, forward_auth_config_propagated_to_peer_clients) {
  // When forward_auth is false (default), PeerClients should not forward auth headers.
  // This is indirectly tested via fan_out_get tests above.
  // Here we just verify the config is accepted without error.
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  config.forward_auth = false;

  AggregationConfig::PeerConfig peer;
  peer.url = dead_url(0);
  peer.name = "test_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  EXPECT_EQ(manager.peer_count(), 1u);
}

// =============================================================================
// Helper: RAII wrapper for a mock HTTP server
// =============================================================================

/**
 * @brief RAII wrapper for httplib::Server that starts listening on a random port
 * and stops + joins on destruction. All mock server tests use this pattern.
 */
class MockPeerServer {
 public:
  MockPeerServer() = default;

  ~MockPeerServer() {
    stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  // Non-copyable, non-movable
  MockPeerServer(const MockPeerServer &) = delete;
  MockPeerServer & operator=(const MockPeerServer &) = delete;
  MockPeerServer(MockPeerServer &&) = delete;
  MockPeerServer & operator=(MockPeerServer &&) = delete;

  httplib::Server & server() {
    if (!server_) {
      server_ = std::make_unique<httplib::Server>();
    }
    return *server_;
  }

  /**
   * @brief Bind to a random port and start listening in a background thread.
   * @return The port number the server is listening on.
   */
  int start() {
    port_ = server_->bind_to_any_port("127.0.0.1");
    thread_ = std::thread([this]() {
      server_->listen_after_bind();
    });
    // stop() only interrupts a server that is already listening. Returning
    // before that leaves a teardown able to run first, and the listen then
    // never ends.
    server_->wait_until_ready();
    return port_;
  }

  /**
   * @brief Stop listening. Idempotent, and the only route to the server's stop.
   *
   * httplib's Server::stop() asserts the listening socket is still valid
   * whenever the server reports itself running, but it is the listen thread
   * that clears the running flag - and only once it comes back out of accept(),
   * which the shutdown of the socket does not promise to do promptly. A second
   * stop() issued before that sees a running server whose socket has already
   * been taken away, and the assertion aborts the whole binary. A build with
   * NDEBUG drops the assertion and hides it; the RoboStack toolchain keeps it,
   * which is where the abort surfaces.
   *
   * Issuing the stop exactly once removes the second call rather than trying to
   * order it, so nothing here waits on accept() coming back. The join stays in
   * the destructor, where the thread's exit is the last thing anyone needs.
   */
  void stop() {
    if (stop_issued_ || !server_) {
      return;
    }
    stop_issued_ = true;
    server_->stop();
  }

  int port() const {
    return port_;
  }

  std::string url() const {
    return "http://127.0.0.1:" + std::to_string(port_);
  }

 private:
  std::unique_ptr<httplib::Server> server_;
  std::thread thread_;
  int port_{0};
  bool stop_issued_{false};
};

/**
 * @brief Install standard entity endpoints on a mock server that return
 * the given areas, components, apps, and functions counts.
 * Each entity gets a simple {"id":"entity_N","name":"Entity N"} shape.
 */
static void install_entity_endpoints(httplib::Server & svr, size_t num_areas, size_t num_components, size_t num_apps,
                                     size_t num_functions) {
  // Health endpoint (required to mark peer as healthy)
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });

  // Areas list
  svr.Get("/api/v1/areas", [num_areas](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    for (size_t i = 0; i < num_areas; ++i) {
      items.push_back({{"id", "area_" + std::to_string(i)}, {"name", "Area " + std::to_string(i)}});
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  // Area subareas (empty for all areas)
  svr.Get(R"(/api/v1/areas/([^/]+)/subareas)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  // Components list
  svr.Get("/api/v1/components", [num_components](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    for (size_t i = 0; i < num_components; ++i) {
      items.push_back({{"id", "comp_" + std::to_string(i)}, {"name", "Component " + std::to_string(i)}});
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  // Component detail (for relationship data)
  svr.Get(R"(/api/v1/components/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    // Check it's not a sub-resource path
    std::string match = req.matches[1].str();
    if (match.find('/') != std::string::npos) {
      res.status = 404;
      return;
    }
    res.set_content(nlohmann::json({{"id", match}, {"name", match}}).dump(), "application/json");
  });

  // Component subcomponents (empty for all components)
  svr.Get(R"(/api/v1/components/([^/]+)/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  // Apps list
  svr.Get("/api/v1/apps", [num_apps](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    for (size_t i = 0; i < num_apps; ++i) {
      items.push_back({{"id", "app_" + std::to_string(i)}, {"name", "App " + std::to_string(i)}});
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  // Functions list
  svr.Get("/api/v1/functions", [num_functions](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    for (size_t i = 0; i < num_functions; ++i) {
      items.push_back({{"id", "func_" + std::to_string(i)}, {"name", "Function " + std::to_string(i)}});
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  // Function detail (for hosts data)
  svr.Get(R"(/api/v1/functions/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    std::string match = req.matches[1].str();
    res.set_content(nlohmann::json({{"id", match}, {"name", match}}).dump(), "application/json");
  });
}

// =============================================================================
// Explicitly addressed forwarding (forward_request with a target path)
// =============================================================================

TEST(AggregationManager, forward_to_target_path_addresses_the_path_the_caller_chose) {
  // An aggregating entity has no counterpart on the peer, so the request the
  // client sent cannot be replayed there. Measured on the peer's own view of
  // the request line, because a forward that quietly kept the incoming path
  // would still answer 200 from whatever the peer happens to serve.
  MockPeerServer mock;
  std::string seen_path;
  mock.server().Get(R"(/api/v1/(.+))", [&seen_path](const httplib::Request & req, httplib::Response & res) {
    seen_path = req.path;
    res.set_content(R"({"id":"served"})", "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer_0";
  config.peers.push_back(peer);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/functions/vehicle_health/data/pressure_sensor:chassis/brakes/pressure";
  httplib::Response res;

  manager.forward_request("peer_0", req, res, "/api/v1/apps/pressure_sensor/data/chassis/brakes/pressure");

  EXPECT_EQ(res.status, 200);
  EXPECT_EQ(seen_path, "/api/v1/apps/pressure_sensor/data/chassis/brakes/pressure");
}

TEST(AggregationManager, root_operation_address_tracks_owner_support_without_retrying_a_start) {
  MockPeerServer mock;
  std::atomic<bool> exact{false};
  std::atomic<int> starts{0};
  mock.server().Get("/api/v1/health", [&](const httplib::Request &, httplib::Response & res) {
    if (exact.load()) {
      res.set_header("X-Medkit-Root-Operation-Paths", "1");
    }
    res.set_content("{}", "application/json");
  });
  mock.server().Post(R"(/api/v1/(.+))", [&](const httplib::Request & req, httplib::Response & res) {
    ++starts;
    res.set_content(req.path, "text/plain");
  });
  auto config = make_config(1);
  config.timeout_ms = 5000;
  config.peers.front().url = "http://127.0.0.1:" + std::to_string(mock.start());
  AggregationManager manager(config);
  httplib::Request req;
  req.method = "POST";
  req.path = "/api/v1/areas/vehicle/operations/controller:reset/executions";
  int expected = 0;
  for (bool supported : {false, true, false}) {
    exact.store(supported);
    manager.check_all_health();
    ASSERT_EQ(manager.healthy_peer_count(), 1u);
    httplib::Response res;
    manager.forward_request("peer_0", req, res, "/api/v1/apps/controller/operations//reset/executions");
    EXPECT_EQ(res.body, supported ? "/api/v1/apps/controller/operations//reset/executions"
                                  : "/api/v1/apps/controller/operations/reset/executions");
    EXPECT_EQ(starts.load(), ++expected);
    auto transit = req;
    transit.path = "/api/v1/apps/controller/operations//reset/executions";
    httplib::Response forwarded;
    manager.forward_request("peer_0", transit, forwarded);
    EXPECT_EQ(forwarded.body, res.body);
    EXPECT_EQ(starts.load(), ++expected);
  }
}

TEST(AggregationManager, forward_to_target_path_sends_the_target_as_given) {
  // A member renamed on collision is known to its own gateway by the original
  // id, and the caller builds the target path from the rename recorded on the
  // member. The target is sent as given: one that still reads `peer_0__...` is
  // the peer's own id, which stripping by spelling would turn into another.
  MockPeerServer mock;
  std::string seen_path;
  mock.server().Get(R"(/api/v1/(.+))", [&seen_path](const httplib::Request & req, httplib::Response & res) {
    seen_path = req.path;
    res.set_content(R"({"id":"served"})", "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer_0";
  config.peers.push_back(peer);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/functions/vehicle_health/data/peer_0__shared_sensor:chassis/brakes/pressure";
  httplib::Response res;

  manager.forward_request("peer_0", req, res, "/api/v1/apps/peer_0__shared_sensor/data/chassis/brakes/pressure");

  EXPECT_EQ(res.status, 200);
  EXPECT_EQ(seen_path, "/api/v1/apps/peer_0__shared_sensor/data/chassis/brakes/pressure");
}

TEST(AggregationManager, forward_to_target_path_refuses_a_target_outside_the_api) {
  // The target is assembled from client-supplied ids, so it is exactly as
  // untrusted as the incoming path and gets the same SSRF guard. A guard that
  // checked the incoming path instead would pass this, because the incoming
  // path is a perfectly ordinary API path.
  MockPeerServer mock;
  std::atomic<bool> reached{false};
  mock.server().Get(R"(/(.*))", [&reached](const httplib::Request &, httplib::Response & res) {
    reached = true;
    res.set_content("{}", "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer_0";
  config.peers.push_back(peer);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/functions/vehicle_health/data/admin:x";
  httplib::Response res;

  manager.forward_request("peer_0", req, res, "/admin/shutdown");

  EXPECT_EQ(res.status, 400);
  EXPECT_FALSE(reached.load());
}

TEST(AggregationManager, forward_without_a_target_path_still_addresses_the_incoming_one) {
  // The two-argument form is the whole-entity forward and must keep replaying
  // the client's own path.
  MockPeerServer mock;
  std::string seen_path;
  mock.server().Get(R"(/api/v1/(.+))", [&seen_path](const httplib::Request & req, httplib::Response & res) {
    seen_path = req.path;
    res.set_content(R"({"id":"served"})", "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer_0";
  config.peers.push_back(peer);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/camera_driver/data";
  httplib::Response res;

  manager.forward_request("peer_0", req, res);

  EXPECT_EQ(res.status, 200);
  EXPECT_EQ(seen_path, "/api/v1/apps/camera_driver/data");
}

// =============================================================================
// max_entities_per_peer safety limit test
// =============================================================================

TEST(AggregationManager, fetch_and_merge_skips_peer_exceeding_entity_limit) {
  // Set up a mock server that returns more entities than the safety limit.
  // The default limit is 10000; we set a small limit for test speed.
  MockPeerServer mock;
  // Return 60 entities total: 10 areas + 20 components + 20 apps + 10 functions
  install_entity_endpoints(mock.server(), 10, 20, 20, 10);
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "big_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);

  // Make the peer healthy
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  // Use a limit smaller than the 60 entities the peer returns -> should skip
  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {}, /*max_entities_per_peer=*/50);

  // The peer should have been skipped, so merged result is just the empty locals
  EXPECT_TRUE(result.areas.empty());
  EXPECT_TRUE(result.components.empty());
  EXPECT_TRUE(result.apps.empty());
  EXPECT_TRUE(result.functions.empty());
  EXPECT_TRUE(result.routing_table.empty());
}

TEST(AggregationManager, fetch_and_merge_accepts_peer_under_entity_limit) {
  // Same setup but with a limit higher than the total entities
  MockPeerServer mock;
  install_entity_endpoints(mock.server(), 2, 3, 4, 1);
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "small_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  // 2+3+4+1 = 10 entities, limit is 100 -> should accept
  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {}, /*max_entities_per_peer=*/100);

  // Peer entities should be merged in
  EXPECT_EQ(result.areas.size(), 2u);
  EXPECT_EQ(result.components.size(), 3u);
  EXPECT_EQ(result.apps.size(), 4u);
  EXPECT_EQ(result.functions.size(), 1u);
  // Remote entities should have routing table entries (apps and components are
  // remote-only, so they get routing entries; areas and functions get merged by ID
  // but still need routing for non-colliding remote entities)
  EXPECT_FALSE(result.routing_table.empty());
}

TEST(AggregationManager, fetch_and_merge_uses_default_10k_limit) {
  // Verify that the default parameter value is 10000 by calling without explicit limit.
  // With a small mock peer, it should always be accepted.
  MockPeerServer mock;
  install_entity_endpoints(mock.server(), 1, 1, 1, 1);
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "normal_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  // Use default limit (10000)
  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  EXPECT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.functions.size(), 1u);
}

// =============================================================================
// Function hosts remapped after App collision prefixing
// =============================================================================

TEST(AggregationManager, fetch_and_merge_remaps_function_hosts_after_app_collision) {
  // When a remote peer has App "camera_driver" that collides with a local App
  // "camera_driver", the remote App gets prefixed to "peer_cam__camera_driver".
  // A remote Function referencing "camera_driver" in its hosts must have that
  // host updated to the prefixed ID.
  MockPeerServer mock;

  // Health endpoint
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });

  // Areas: empty
  mock.server().Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  // Components: empty
  mock.server().Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  mock.server().Get(R"(/api/v1/components/([^/]+)/subcomponents)",
                    [](const httplib::Request &, httplib::Response & res) {
                      res.set_content(R"({"items":[]})", "application/json");
                    });

  // Apps: "camera_driver", which will collide with local, and "lidar_driver"
  mock.server().Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "camera_driver"}, {"name", "Camera Driver"}});
    items.push_back({{"id", "lidar_driver"}, {"name", "Lidar Driver"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  // Functions: one function referencing "camera_driver" in hosts
  mock.server().Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back(
        {{"id", "perception"}, {"name", "Perception"}, {"x-medkit", {{"hosts", {"camera_driver", "lidar_driver"}}}}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  mock.server().Get(R"(/api/v1/functions/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    std::string match = req.matches[1].str();
    if (match == "perception") {
      res.set_content(
          R"({"id":"perception","name":"Perception","x-medkit":{"hosts":["camera_driver","lidar_driver"]}})",
          "application/json");
    } else {
      res.status = 404;
    }
  });

  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer_cam";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  // Local apps: one "camera_driver" that will cause collision
  App local_app;
  local_app.id = "camera_driver";
  local_app.name = "Camera Driver";
  local_app.source = "manifest";

  auto result = manager.fetch_and_merge_peer_entities({}, {}, {local_app}, {});

  // The remote app should be prefixed
  ASSERT_EQ(result.apps.size(), 3u);
  EXPECT_EQ(result.apps[0].id, "camera_driver");            // local
  EXPECT_EQ(result.apps[1].id, "peer_cam__camera_driver");  // remote, prefixed
  EXPECT_EQ(result.apps[2].id, "lidar_driver");             // remote, no collision

  // The remote function's hosts should reference the prefixed app ID
  ASSERT_EQ(result.functions.size(), 1u);
  EXPECT_EQ(result.functions[0].id, "perception");

  // Check that "camera_driver" was remapped to "peer_cam__camera_driver" in hosts
  auto & hosts = result.functions[0].hosts;
  bool has_prefixed = std::find(hosts.begin(), hosts.end(), "peer_cam__camera_driver") != hosts.end();
  bool has_original = std::find(hosts.begin(), hosts.end(), "camera_driver") != hosts.end();
  EXPECT_TRUE(has_prefixed) << "Function hosts should contain prefixed 'peer_cam__camera_driver'";
  EXPECT_FALSE(has_original) << "Function hosts should NOT contain original 'camera_driver' after remap";

  // "lidar_driver" should be unchanged (no collision for that app)
  bool has_lidar = std::find(hosts.begin(), hosts.end(), "lidar_driver") != hosts.end();
  EXPECT_TRUE(has_lidar) << "Function hosts should still contain 'lidar_driver'";
}

TEST(AggregationManager, a_function_whose_members_could_not_be_read_is_not_published_memberless) {
  // A Function's `hosts` live only in its detail response: the list endpoint
  // carries none. So a detail request that does not answer leaves the fetch
  // holding a Function it cannot describe. Publishing it anyway asserts the
  // Function has no members, which is a statement the peer never made, and
  // retention then keeps that statement after the peer is gone.
  MockPeerServer mock;

  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  mock.server().Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  mock.server().Get(R"(/api/v1/components/([^/]+)/subcomponents)",
                    [](const httplib::Request &, httplib::Response & res) {
                      res.set_content(R"({"items":[]})", "application/json");
                    });
  mock.server().Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "brake_monitor"}, {"name", "Brake Monitor"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  // The list names the Function, exactly as a real gateway does: no hosts.
  mock.server().Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "vehicle_health"}, {"name", "Vehicle Health"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  // The detail, which is the only source of members, does not answer.
  mock.server().Get(R"(/api/v1/functions/([^/]+))", [](const httplib::Request &, httplib::Response & res) {
    res.status = 500;
  });

  AggregationConfig config;
  config.enabled = true;
  AggregationConfig::PeerConfig peer;
  peer.name = "brake_ecu";
  const int port = mock.start();
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();
  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  auto it = std::find_if(result.functions.begin(), result.functions.end(), [](const Function & f) {
    return f.id == "vehicle_health";
  });
  if (it != result.functions.end()) {
    EXPECT_FALSE(it->hosts.empty())
        << "a Function was published with no members after the only request that reports them failed";
  }
}

// =============================================================================
// A refresh describes the peer or it does not
// =============================================================================

namespace {

/// Switches that stop one of a peer's routes from answering, so a test can flip
/// exactly one thing between two refreshes of the same peer.
struct PeerFaults {
  std::atomic<bool> subareas_fail{false};
  std::atomic<bool> subcomponent_detail_fails{false};
  std::atomic<bool> function_detail_fails{false};
};

/// A peer whose picture is complete, with the structure its list endpoints omit
/// living where a real gateway puts it: subareas and subcomponents behind their
/// nested routes, a Component's relationships and a Function's hosts behind the
/// per-entity detail. Everything is manifest-declared, so it is retained when
/// the peer stops being readable.
void install_complete_peer(httplib::Server & svr, PeerFaults & faults) {
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });

  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"vehicle","name":"Vehicle","x-medkit":{"source":"manifest"}}]})",
                    "application/json");
  });
  svr.Get(R"(/api/v1/areas/([^/]+)/subareas)", [&faults](const httplib::Request & req, httplib::Response & res) {
    if (faults.subareas_fail.load()) {
      res.status = 500;
      return;
    }
    if (req.matches[1].str() == "vehicle") {
      res.set_content(R"({"items":[{"id":"sensors","name":"Sensors","x-medkit":{"source":"manifest"}}]})",
                      "application/json");
      return;
    }
    res.set_content(R"({"items":[]})", "application/json");
  });

  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"robot_alpha","name":"Robot Alpha","x-medkit":{"source":"manifest"}},)"
                    R"({"id":"compute_unit","name":"Compute Unit","x-medkit":{"source":"manifest"}}]})",
                    "application/json");
  });
  // The nested list carries ids and names, as the gateway's own collection
  // responses do; the relationships are only in the detail below.
  svr.Get(R"(/api/v1/components/([^/]+)/subcomponents)", [](const httplib::Request & req, httplib::Response & res) {
    if (req.matches[1].str() == "robot_alpha") {
      res.set_content(R"({"items":[{"id":"perception_ecu","name":"Perception ECU","x-medkit":{"source":"manifest"}}]})",
                      "application/json");
      return;
    }
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get(R"(/api/v1/components/([^/]+))", [&faults](const httplib::Request & req, httplib::Response & res) {
    if (req.matches[1].str() == "compute_unit") {
      res.set_content(R"({"id":"compute_unit","name":"Compute Unit","x-medkit":{"source":"manifest"}})",
                      "application/json");
      return;
    }
    if (req.matches[1].str() != "perception_ecu") {
      res.set_content(R"({"id":"robot_alpha","name":"Robot Alpha","x-medkit":{"source":"manifest"}})",
                      "application/json");
      return;
    }
    if (faults.subcomponent_detail_fails.load()) {
      res.status = 500;
      return;
    }
    res.set_content(R"({"id":"perception_ecu","name":"Perception ECU","x-medkit":{"source":"manifest",)"
                    R"("parentComponentId":"robot_alpha","dependsOn":["compute_unit"]}})",
                    "application/json");
  });

  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"brake_monitor","name":"Brake Monitor",)"
                    R"("x-medkit":{"source":"manifest","is_online":true}}]})",
                    "application/json");
  });
  svr.Get(R"(/api/v1/apps/([^/]+)/operations)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"vehicle_health","name":"Vehicle Health"}]})", "application/json");
  });
  svr.Get(R"(/api/v1/functions/([^/]+))", [&faults](const httplib::Request &, httplib::Response & res) {
    if (faults.function_detail_fails.load()) {
      res.status = 500;
      return;
    }
    res.set_content(R"({"id":"vehicle_health","name":"Vehicle Health",)"
                    R"("x-medkit":{"source":"manifest","hosts":["brake_monitor"]}})",
                    "application/json");
  });
}

/// The entity carrying `id`, or nullptr. Order within a merged collection is
/// not part of any promise, so tests look entities up rather than index them.
template <class Entity>
const Entity * find_entity(const std::vector<Entity> & entities, const std::string & id) {
  for (const auto & entity : entities) {
    if (entity.id == id) {
      return &entity;
    }
  }
  return nullptr;
}

AggregationConfig config_for(const std::string & peer_name, int port) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 2000;
  AggregationConfig::PeerConfig peer;
  peer.name = peer_name;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  config.peers.push_back(peer);
  return config;
}

}  // namespace

TEST(AggregationManager, a_subarea_branch_that_could_not_be_read_is_not_dropped_silently) {
  // The list endpoint filters subareas out, so the nested route is the only
  // place they are named. A refresh that cannot read it holds an area tree one
  // branch short of what the peer described.
  PeerFaults faults;
  MockPeerServer mock;
  install_complete_peer(mock.server(), faults);
  const int port = mock.start();

  AggregationManager manager(config_for("zone_peer", port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto complete = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  ASSERT_NE(find_entity(complete.areas, "vehicle"), nullptr);
  ASSERT_NE(find_entity(complete.areas, "sensors"), nullptr) << "the mock never served the subarea branch";

  faults.subareas_fail.store(true);
  auto partial = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  EXPECT_EQ(find_entity(partial.areas, "vehicle") != nullptr, find_entity(partial.areas, "sensors") != nullptr)
      << "the area tree kept a parent and lost its branch: a client sees a shape the peer never described";
}

TEST(AggregationManager, a_subcomponent_whose_detail_could_not_be_read_is_not_published_without_relationships) {
  // A Component's parent and dependencies live in its detail response. Built
  // from the nested list alone it is a Component asserted to have neither.
  PeerFaults faults;
  MockPeerServer mock;
  install_complete_peer(mock.server(), faults);
  const int port = mock.start();

  AggregationManager manager(config_for("ecu_peer", port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto complete = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const Component * described = find_entity(complete.components, "perception_ecu");
  ASSERT_NE(described, nullptr);
  ASSERT_EQ(described->parent_component_id, "robot_alpha") << "the mock never served the relationships";
  ASSERT_EQ(described->depends_on.size(), 1u);

  faults.subcomponent_detail_fails.store(true);
  auto partial = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  const Component * kept = find_entity(partial.components, "perception_ecu");
  ASSERT_NE(kept, nullptr) << "a declared subcomponent vanished while its peer still declares it";
  EXPECT_EQ(kept->parent_component_id, "robot_alpha")
      << "a subcomponent was published with its relationships stripped after the only request that reports them "
         "failed";
  EXPECT_EQ(kept->depends_on.size(), 1u);
}

TEST(AggregationManager, a_peer_that_does_not_offer_the_nested_routes_still_aggregates) {
  // A gateway older than the nested collection routes answers 404 for them.
  // That is a version boundary, not a failed read: everything else the peer
  // says still stands, and aggregation across the boundary keeps working.
  MockPeerServer mock;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"zone_a","name":"Zone A"}]})", "application/json");
  });
  mock.server().Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu_1","name":"ECU 1"}]})", "application/json");
  });
  mock.server().Get(R"(/api/v1/components/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    res.set_content(nlohmann::json({{"id", req.matches[1].str()}, {"name", "ECU 1"}}).dump(), "application/json");
  });
  mock.server().Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"nav","name":"Navigation"}]})", "application/json");
  });
  mock.server().Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"drive","name":"Drive"}]})", "application/json");
  });
  mock.server().Get(R"(/api/v1/functions/([^/]+))", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"drive","name":"Drive","x-medkit":{"hosts":["nav"]}})", "application/json");
  });
  // /areas/{id}/subareas, /components/{id}/subcomponents and
  // /apps/{id}/operations are deliberately absent: this peer predates them.
  const int port = mock.start();

  AggregationManager manager(config_for("old_peer", port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  EXPECT_NE(find_entity(result.areas, "zone_a"), nullptr) << "an absent nested route swallowed the whole peer";
  EXPECT_NE(find_entity(result.components, "ecu_1"), nullptr);
  EXPECT_NE(find_entity(result.apps, "nav"), nullptr);
  const Function * function = find_entity(result.functions, "drive");
  ASSERT_NE(function, nullptr);
  EXPECT_EQ(function->hosts.size(), 1u);
}

TEST(AggregationManager, a_peer_reporting_one_entity_as_not_responding_still_describes_the_rest_of_itself) {
  // What a middle gateway in a chain answers once its own leaf goes quiet: it
  // still lists the leaf's declared Component but answers `504 not-responding`
  // for the detail. That names the entity and reports it unreachable, so it is
  // read as such - the middle gateway is healthy and everything else it says
  // still stands.
  MockPeerServer mock;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  mock.server().Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu_b","name":"ECU B","x-medkit":{"source":"manifest"}},)"
                    R"({"id":"ecu_c","name":"ECU C","x-medkit":{"source":"manifest"}}]})",
                    "application/json");
  });
  mock.server().Get(R"(/api/v1/components/([^/]+)/subcomponents)",
                    [](const httplib::Request &, httplib::Response & res) {
                      res.set_content(R"({"items":[]})", "application/json");
                    });
  mock.server().Get(R"(/api/v1/components/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    if (req.matches[1].str() == "ecu_c") {
      res.status = 504;
      res.set_content(R"({"error_code":"not-responding","message":"Member 'ecu_c' is not available",)"
                      R"("parameters":{"entity_id":"ecu_c"}})",
                      "application/json");
      return;
    }
    res.set_content(R"({"id":"ecu_b","name":"ECU B","x-medkit":{"source":"manifest","dependsOn":["ecu_c"]}})",
                    "application/json");
  });
  mock.server().Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"brake_monitor","name":"Brake Monitor"}]})", "application/json");
  });
  mock.server().Get(R"(/api/v1/apps/([^/]+)/operations)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  mock.server().Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  const int port = mock.start();

  AggregationManager manager(config_for("middle_gateway", port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  const Component * own = find_entity(result.components, "ecu_b");
  ASSERT_NE(own, nullptr) << "one entity the peer could not describe swallowed everything else it said";
  EXPECT_EQ(own->depends_on.size(), 1u);
  EXPECT_TRUE(own->available);
  EXPECT_NE(find_entity(result.apps, "brake_monitor"), nullptr);

  const Component * far = find_entity(result.components, "ecu_c");
  ASSERT_NE(far, nullptr) << "the peer still names this Component, so it is not absent";
  EXPECT_FALSE(far->available) << "the peer said this Component cannot be reached and that is not carried";
}

TEST(AggregationManager, an_incomplete_refresh_does_not_replace_the_declaration_a_silent_peer_is_remembered_by) {
  // The user-visible bug: one failed detail request overwrites the last good
  // declaration with a memberless one, and retention then serves that forever.
  PeerFaults faults;
  {
    MockPeerServer mock;
    install_complete_peer(mock.server(), faults);
    const int port = mock.start();

    AggregationManager manager(config_for("brake_ecu", port));
    manager.check_all_health();
    ASSERT_EQ(manager.healthy_peer_count(), 1u);

    auto complete = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
    const Function * described = find_entity(complete.functions, "vehicle_health");
    ASSERT_NE(described, nullptr);
    ASSERT_EQ(described->hosts.size(), 1u) << "the mock never served the Function's members";

    // One refresh in the middle cannot read the members.
    faults.function_detail_fails.store(true);
    manager.fetch_and_merge_peer_entities({}, {}, {}, {});

    // Then the peer goes away for good and only the retained picture is left.
    mock.stop();
    manager.check_all_health();
    ASSERT_EQ(manager.healthy_peer_count(), 0u);

    auto silent = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
    const Function * retained = find_entity(silent.functions, "vehicle_health");
    ASSERT_NE(retained, nullptr) << "a declared Function vanished when its peer went quiet";
    ASSERT_EQ(retained->hosts.size(), 1u)
        << "the retained Function lost its members: an incomplete refresh became the record of what the peer "
           "declared";
    EXPECT_EQ(retained->hosts[0], "brake_monitor");
  }
}

TEST(AggregationManager, an_incomplete_refresh_from_a_reachable_peer_does_not_report_its_entities_unavailable) {
  // `available:false` answers "can a request get there". A peer whose health
  // check passes can be reached; failing to read one of its routes says
  // something about this refresh, not about the peer.
  PeerFaults faults;
  MockPeerServer mock;
  install_complete_peer(mock.server(), faults);
  const int port = mock.start();

  AggregationManager manager(config_for("live_peer", port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto complete = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const App * live = find_entity(complete.apps, "brake_monitor");
  ASSERT_NE(live, nullptr);
  ASSERT_TRUE(live->available);
  ASSERT_TRUE(live->is_online);

  faults.function_detail_fails.store(true);
  auto incomplete = manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  const App * kept = find_entity(incomplete.apps, "brake_monitor");
  ASSERT_NE(kept, nullptr);
  EXPECT_TRUE(kept->available)
      << "a peer that answers its health check was reported unreachable because one of its routes could not be read";
  EXPECT_TRUE(kept->is_online) << "a running app was reported offline by a refresh that never asked about it";
  EXPECT_EQ(manager.healthy_peer_count(), 1u) << "the peer was still answering; it must not be counted as silent";
}

TEST(AggregationManager, a_peer_that_dies_mid_refresh_reports_its_entities_unavailable) {
  // The other half of the same rule, taken where it is actually decided: the
  // health check that gates a refresh is taken before it, so a peer that dies
  // after it passes is inside the refresh and the failed fetch is the first
  // this gateway hears of it. Availability has to follow the peer as it is
  // now, not the flag from before.
  PeerFaults faults;
  {
    MockPeerServer mock;
    install_complete_peer(mock.server(), faults);
    const int port = mock.start();

    AggregationManager manager(config_for("dying_peer", port));
    manager.check_all_health();
    ASSERT_EQ(manager.healthy_peer_count(), 1u);

    auto complete = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
    ASSERT_NE(find_entity(complete.apps, "brake_monitor"), nullptr);

    mock.stop();
    ASSERT_EQ(manager.healthy_peer_count(), 1u) << "the refresh must start out believing the peer is there";

    auto silent = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
    const App * retained = find_entity(silent.apps, "brake_monitor");
    ASSERT_NE(retained, nullptr) << "a declared entity vanished when its peer went quiet";
    EXPECT_FALSE(retained->available) << "a peer that stopped answering during the refresh was reported reachable";
    EXPECT_FALSE(retained->is_online) << "a retained app is not observably running";
  }
}

// =============================================================================
// fan_out_get happy-path tests with mock server
// =============================================================================

TEST(AggregationManager, fan_out_get_merges_items_from_single_healthy_peer) {
  MockPeerServer mock;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {
        {"items", {{{"id", "comp_a"}, {"name", "Component A"}}, {{"id", "comp_b"}, {"name", "Component B"}}}}};
    res.set_content(body.dump(), "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "mock_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto result = manager.fan_out_get("/api/v1/components", "");

  ASSERT_TRUE(result.merged_items.is_array());
  EXPECT_EQ(result.merged_items.size(), 2u);
  EXPECT_EQ(result.merged_items[0]["id"], "comp_a");
  EXPECT_EQ(result.merged_items[1]["id"], "comp_b");
  EXPECT_FALSE(result.is_partial);
  EXPECT_TRUE(result.failed_peers.empty());
}

TEST(AggregationManager, fan_out_get_merges_items_from_multiple_peers) {
  MockPeerServer mock1;
  mock1.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock1.server().Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {{"items", {{{"id", "app_x"}}}}};
    res.set_content(body.dump(), "application/json");
  });

  MockPeerServer mock2;
  mock2.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock2.server().Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {{"items", {{{"id", "app_y"}}, {{"id", "app_z"}}}}};
    res.set_content(body.dump(), "application/json");
  });

  int port1 = mock1.start();
  int port2 = mock2.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer1;
  peer1.url = "http://127.0.0.1:" + std::to_string(port1);
  peer1.name = "peer_alpha";
  config.peers.push_back(peer1);

  AggregationConfig::PeerConfig peer2;
  peer2.url = "http://127.0.0.1:" + std::to_string(port2);
  peer2.name = "peer_beta";
  config.peers.push_back(peer2);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);

  auto result = manager.fan_out_get("/api/v1/apps", "");

  ASSERT_TRUE(result.merged_items.is_array());
  EXPECT_EQ(result.merged_items.size(), 3u);
  EXPECT_FALSE(result.is_partial);
  EXPECT_TRUE(result.failed_peers.empty());
}

TEST(AggregationManager, fan_out_get_partial_results_one_peer_fails) {
  // peer_ok returns items, peer_bad returns 500
  MockPeerServer mock_ok;
  mock_ok.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock_ok.server().Get("/api/v1/data", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {{"items", {{{"id", "item_1"}}}}};
    res.set_content(body.dump(), "application/json");
  });

  MockPeerServer mock_bad;
  mock_bad.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock_bad.server().Get("/api/v1/data", [](const httplib::Request &, httplib::Response & res) {
    res.status = 500;
    res.set_content(R"({"error":"internal"})", "application/json");
  });

  int port_ok = mock_ok.start();
  int port_bad = mock_bad.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer_ok;
  peer_ok.url = "http://127.0.0.1:" + std::to_string(port_ok);
  peer_ok.name = "peer_ok";
  config.peers.push_back(peer_ok);

  AggregationConfig::PeerConfig peer_bad;
  peer_bad.url = "http://127.0.0.1:" + std::to_string(port_bad);
  peer_bad.name = "peer_bad";
  config.peers.push_back(peer_bad);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);

  auto result = manager.fan_out_get("/api/v1/data", "");

  // Should have partial results: items from peer_ok, failure from peer_bad
  ASSERT_TRUE(result.merged_items.is_array());
  EXPECT_EQ(result.merged_items.size(), 1u);
  EXPECT_EQ(result.merged_items[0]["id"], "item_1");
  EXPECT_TRUE(result.is_partial);
  ASSERT_EQ(result.failed_peers.size(), 1u);
  EXPECT_EQ(result.failed_peers[0], "peer_bad");
  EXPECT_EQ(result.complete_collections.count("peer_ok"), 1u);
  EXPECT_EQ(result.complete_collections.count("peer_bad"), 0u);
}

TEST(AggregationManager, fan_out_get_counts_a_peer_that_does_not_serve_the_resource_as_an_answer) {
  // One peer has faults.enabled: false and answers 404
  // x-medkit-resource-not-supported. It holds no faults: the result is
  // complete, not partial with that peer failed. Another 404 (no vendor code)
  // still fails, so the rule is the vendor code and not the status.
  auto make_peer = [](MockPeerServer & mock, int status, const std::string & body) {
    mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
      res.set_content(R"({"status":"healthy"})", "application/json");
    });
    mock.server().Get("/api/v1/faults", [status, body](const httplib::Request &, httplib::Response & res) {
      res.status = status;
      res.set_content(body, "application/json");
    });
  };
  MockPeerServer mock_ok;
  make_peer(mock_ok, 200, R"({"items":[{"code":"F1"}]})");
  MockPeerServer mock_off;
  make_peer(mock_off, 404,
            R"({"error_code":"vendor-error","vendor_code":"x-medkit-resource-not-supported",)"
            R"("message":"Resource 'faults' is not supported on this gateway","parameters":{"resource":"faults"}})");
  MockPeerServer mock_404;
  make_peer(mock_404, 404, R"({"error_code":"vendor-error","vendor_code":"x-medkit-other","message":"no"})");
  const int port_ok = mock_ok.start();
  const int port_off = mock_off.start();
  const int port_404 = mock_404.start();
  auto config_for = [](const std::string & second, int second_port, int first_port) {
    AggregationConfig config;
    config.enabled = true;
    config.timeout_ms = 5000;
    for (const auto & [name, port] : {std::pair<std::string, int>{"peer_ok", first_port}, {second, second_port}}) {
      AggregationConfig::PeerConfig peer;
      peer.name = name;
      peer.url = "http://127.0.0.1:" + std::to_string(port);
      config.peers.push_back(peer);
    }
    return config;
  };

  AggregationManager manager(config_for("peer_off", port_off, port_ok));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto result = manager.fan_out_get("/api/v1/faults", "");
  ASSERT_EQ(result.merged_items.size(), 1u);
  EXPECT_FALSE(result.is_partial);
  EXPECT_TRUE(result.failed_peers.empty());

  EXPECT_EQ(result.complete_collections.count("peer_off"), 0u);
  MockPeerServer mock_empty;
  make_peer(mock_empty, 200, R"({"items":[]})");
  AggregationManager empty(config_for("peer_empty", mock_empty.start(), port_ok));
  empty.check_all_health();
  auto answered = empty.fan_out_get("/api/v1/faults", "");
  EXPECT_EQ(answered.complete_collections.count("peer_empty"), 1u);

  AggregationManager other(config_for("peer_404", port_404, port_ok));
  other.check_all_health();
  ASSERT_EQ(other.healthy_peer_count(), 2u);
  auto failed = other.fan_out_get("/api/v1/faults", "");
  EXPECT_TRUE(failed.is_partial);
  ASSERT_EQ(failed.failed_peers.size(), 1u);
  EXPECT_EQ(failed.failed_peers[0], "peer_404");
}

TEST(AggregationManager, instance_id_is_random_per_manager) {
  AggregationConfig config;
  config.enabled = true;
  AggregationManager first(config);
  AggregationManager second(config);
  EXPECT_EQ(first.instance_id().size(), 32u);
  EXPECT_EQ(first.instance_id().find_first_not_of("0123456789abcdef"), std::string::npos);
  EXPECT_NE(first.instance_id(), second.instance_id());
}

TEST(AggregationManager, fan_out_get_sends_extra_headers_next_to_no_fan_out) {
  MockPeerServer mock;
  std::string captured_visited;
  bool captured_no_fan_out = false;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/faults", [&](const httplib::Request & req, httplib::Response & res) {
    captured_visited = req.get_header_value(kFanOutVisitedHeader);
    captured_no_fan_out = req.has_header("X-Medkit-No-Fan-Out");
    res.set_content(R"({"items":[]})", "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto result = manager.fan_out_get("/api/v1/faults", "", nullptr, {{kFanOutVisitedHeader, "aaaa,bbbb"}});

  EXPECT_FALSE(result.is_partial);
  EXPECT_EQ(captured_visited, "aaaa,bbbb");
  EXPECT_TRUE(captured_no_fan_out);
}

namespace {

/// A peer answering /health with `instance_id` and /faults with `faults_body`.
void serve_fault_peer(MockPeerServer & mock, const std::string & instance_id, const std::string & faults_body,
                      int * fault_calls) {
  mock.server().Get("/api/v1/health", [instance_id](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {{"status", "healthy"}};
    if (!instance_id.empty()) {
      body["x-medkit-instance-id"] = instance_id;
    }
    res.set_content(body.dump(), "application/json");
  });
  mock.server().Get("/api/v1/faults", [faults_body, fault_calls](const httplib::Request &, httplib::Response & res) {
    ++*fault_calls;
    res.set_content(faults_body, "application/json");
  });
}

AggregationConfig one_peer_config(int port) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "peer_b";
  config.peers.push_back(peer);
  return config;
}

}  // namespace

TEST(AggregationManager, fan_out_get_does_not_ask_a_peer_already_on_the_visited_path) {
  MockPeerServer mock;
  int fault_calls = 0;
  serve_fault_peer(mock, "bbbb", R"({"items":[{"fault_code":"X"}]})", &fault_calls);
  AggregationManager manager(one_peer_config(mock.start()));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto skipped = manager.fan_out_get("/api/v1/faults", "", nullptr, {{kFanOutVisitedHeader, "aaaa, bbbb"}});
  EXPECT_EQ(fault_calls, 0);
  EXPECT_TRUE(skipped.merged_items.empty());
  EXPECT_FALSE(skipped.is_partial);

  auto asked = manager.fan_out_get("/api/v1/faults", "", nullptr, {{kFanOutVisitedHeader, "aaaa"}});
  EXPECT_EQ(fault_calls, 1);
  EXPECT_EQ(asked.merged_items.size(), 1u);
}

TEST(AggregationManager, fan_out_get_asks_a_peer_whose_id_is_unknown) {
  // A peer that predates the instance id cannot be recognised; it is asked and
  // its own visited check answers.
  MockPeerServer mock;
  int fault_calls = 0;
  serve_fault_peer(mock, "", R"({"items":[]})", &fault_calls);
  AggregationManager manager(one_peer_config(mock.start()));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  manager.fan_out_get("/api/v1/faults", "", nullptr, {{kFanOutVisitedHeader, "aaaa"}});
  EXPECT_EQ(fault_calls, 1);
}

TEST(AggregationManager, fan_out_get_reports_a_peer_that_answered_partial) {
  MockPeerServer mock;
  int fault_calls = 0;
  serve_fault_peer(mock, "bbbb",
                   R"({"items":[{"fault_code":"B"}],"x-medkit":{"partial":true,"failed_peers":["peer_c"],)"
                   R"("peer_failures":[{"peer":"peer_c","reason":"timeout"}]}})",
                   &fault_calls);
  AggregationManager manager(one_peer_config(mock.start()));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto result = manager.fan_out_get("/api/v1/faults", "");

  EXPECT_EQ(result.merged_items.size(), 1u);
  EXPECT_TRUE(result.is_partial);
  ASSERT_EQ(result.failed_peers.size(), 1u);
  EXPECT_EQ(result.failed_peers[0], "peer_b/peer_c");
  ASSERT_EQ(result.peer_failures.size(), 1u);
  EXPECT_EQ(result.peer_failures[0].peer, "peer_b/peer_c");
  EXPECT_EQ(result.peer_failures[0].reason, "timeout");
}

TEST(AggregationManager, fan_out_get_reads_a_malformed_partial_peer_without_throwing) {
  MockPeerServer mock;
  int fault_calls = 0;
  serve_fault_peer(mock, "bbbb",
                   R"({"items":[],"x-medkit":{"partial":true,"failed_peers":["peer_c",7],)"
                   R"("peer_failures":[{"peer":3},{"peer":"peer_c","reason":false}]}})",
                   &fault_calls);
  AggregationManager manager(one_peer_config(mock.start()));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto result = manager.fan_out_get("/api/v1/faults", "");

  EXPECT_TRUE(result.is_partial);
  ASSERT_EQ(result.peer_failures.size(), 1u);
  EXPECT_EQ(result.peer_failures[0].peer, "peer_b/peer_c");
  EXPECT_EQ(result.peer_failures[0].reason, "unreachable");
}

TEST(AggregationManager, fan_out_get_forwards_auth_header_when_enabled) {
  MockPeerServer mock;
  std::string captured_auth;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/secure-data", [&captured_auth](const httplib::Request & req, httplib::Response & res) {
    if (req.has_header("Authorization")) {
      captured_auth = req.get_header_value("Authorization");
    }
    nlohmann::json body = {{"items", {{{"id", "secret"}}}}};
    res.set_content(body.dump(), "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  config.forward_auth = true;  // Enable auth forwarding

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "secure_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();

  auto result = manager.fan_out_get("/api/v1/secure-data", "Bearer test-jwt-token");

  EXPECT_EQ(result.merged_items.size(), 1u);
  EXPECT_EQ(captured_auth, "Bearer test-jwt-token");
}

TEST(AggregationManager, fan_out_get_does_not_forward_auth_by_default) {
  MockPeerServer mock;
  bool auth_received = false;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/secure-data", [&auth_received](const httplib::Request & req, httplib::Response & res) {
    auth_received = req.has_header("Authorization");
    nlohmann::json body = {{"items", {{{"id", "data"}}}}};
    res.set_content(body.dump(), "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  // forward_auth defaults to false

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "noauth_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();

  auto result = manager.fan_out_get("/api/v1/secure-data", "Bearer should-not-forward");

  EXPECT_EQ(result.merged_items.size(), 1u);
  EXPECT_FALSE(auth_received);
}

// =============================================================================
// Concurrent add/remove peer stress test
// =============================================================================

TEST(AggregationManager, concurrent_add_remove_and_health_check_no_crash) {
  // Exercise locking by concurrently calling add_discovered_peer,
  // remove_discovered_peer, check_all_health, peer_count, and routing
  // table operations from multiple threads. The goal is to verify no
  // TSAN errors, deadlocks, or crashes.
  //
  // We avoid check_all_health() here because peers point to non-routable
  // IPs that would time out (making the test slow). Instead we exercise
  // the shared_lock paths via peer_count/healthy_peer_count/get_peer_status
  // which are fast read-only operations.
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 50;              // Very short timeout (only matters if health is checked)
  config.max_discovered_peers = 1000;  // Allow enough room for stress test

  AggregationManager manager(config);
  EXPECT_EQ(manager.peer_count(), 0u);

  constexpr int NUM_ITERATIONS = 500;

  // Thread 1: repeatedly add peers
  auto adder = std::async(std::launch::async, [&]() {
    for (int i = 0; i < NUM_ITERATIONS; ++i) {
      manager.add_discovered_peer("http://192.168.1." + std::to_string((i % 254) + 1) + ":8080",
                                  "peer_" + std::to_string(i));
    }
  });

  // Thread 2: repeatedly remove peers (overlapping range with adder)
  auto remover = std::async(std::launch::async, [&]() {
    for (int i = 0; i < NUM_ITERATIONS; ++i) {
      manager.remove_discovered_peer("peer_" + std::to_string(i));
    }
  });

  // Thread 3: repeatedly read peer state (shared lock contention)
  auto reader = std::async(std::launch::async, [&]() {
    for (int i = 0; i < NUM_ITERATIONS; ++i) {
      (void)manager.peer_count();
      (void)manager.healthy_peer_count();
      (void)manager.get_peer_status();
    }
  });

  // Thread 4: leaf warning publication (exclusive lock contention)
  auto routing = std::async(std::launch::async, [&]() {
    for (int i = 0; i < NUM_ITERATIONS; ++i) {
      LeafCollisionWarning warning;
      warning.entity_id = "entity_" + std::to_string(i);
      warning.peer_names = {"peer_" + std::to_string(i % 10)};
      manager.set_leaf_warnings({warning});
      (void)manager.get_leaf_warnings();
    }
  });

  adder.get();
  remover.get();
  reader.get();
  routing.get();

  // If we reach here without deadlock or crash, the test passes.
  // The final peer count is non-deterministic due to interleaving, but it
  // should be within [0, NUM_ITERATIONS].
  EXPECT_LE(manager.peer_count(), static_cast<size_t>(NUM_ITERATIONS));
}

TEST(AggregationManager, concurrent_fan_out_with_peer_mutations) {
  // Similar stress test but includes fan_out_get and leaf warning publication
  MockPeerServer mock;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {{"items", {{{"id", "comp_1"}}}}};
    res.set_content(body.dump(), "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 2000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "stable_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();

  constexpr int ITERATIONS = 50;

  // Thread 1: fan-out reads
  auto fan_out_reader = std::async(std::launch::async, [&]() {
    for (int i = 0; i < ITERATIONS; ++i) {
      auto result = manager.fan_out_get("/api/v1/components", "");
      // Result should be valid (not crashed)
      EXPECT_TRUE(result.merged_items.is_array());
    }
  });

  // Thread 2: leaf warning publication
  auto routing_writer = std::async(std::launch::async, [&]() {
    for (int i = 0; i < ITERATIONS; ++i) {
      LeafCollisionWarning warning;
      warning.entity_id = "entity_" + std::to_string(i);
      warning.peer_names = {"stable_peer"};
      manager.set_leaf_warnings({warning});
      (void)manager.get_leaf_warnings();
    }
  });

  // Thread 3: add and remove discovered peers
  auto peer_mutator = std::async(std::launch::async, [&]() {
    for (int i = 0; i < ITERATIONS; ++i) {
      manager.add_discovered_peer("http://10.0.0." + std::to_string((i % 254) + 1) + ":8080",
                                  "dynamic_" + std::to_string(i));
      manager.remove_discovered_peer("dynamic_" + std::to_string(i));
    }
  });

  fan_out_reader.get();
  routing_writer.get();
  peer_mutator.get();

  // No crash or deadlock = success
  SUCCEED();
}

// =============================================================================
// forward_request happy-path with mock server
// =============================================================================

TEST(AggregationManager, forward_request_proxies_to_correct_peer) {
  MockPeerServer mock;
  mock.server().Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  mock.server().Get(R"(/api/v1/apps/camera_driver/data)", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json body = {{"temperature", 42.5}, {"status", "ok"}};
    res.set_content(body.dump(), "application/json");
  });
  int port = mock.start();

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;

  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:" + std::to_string(port);
  peer.name = "proxy_peer";
  config.peers.push_back(peer);

  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/camera_driver/data";
  httplib::Response res;

  manager.forward_request("proxy_peer", req, res);

  EXPECT_EQ(res.status, 200);
  auto body = nlohmann::json::parse(res.body, nullptr, false);
  ASSERT_FALSE(body.is_discarded());
  EXPECT_DOUBLE_EQ(body["temperature"].get<double>(), 42.5);
  EXPECT_EQ(body["status"].get<std::string>(), "ok");
}

// =============================================================================
// SSRF protection: IPv6 and edge-case loopback rejection
// =============================================================================

TEST(AggregationManager, rejects_ipv4_mapped_ipv6_loopback) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  AggregationManager manager(config);

  // IPv4-mapped IPv6 loopback (::ffff:127.0.0.1)
  manager.add_discovered_peer("http://[::ffff:127.0.0.1]:8081", "mapped_loopback");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, rejects_expanded_ipv6_loopback) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  AggregationManager manager(config);

  // Expanded IPv6 loopback (0:0:0:0:0:0:0:1)
  manager.add_discovered_peer("http://[0:0:0:0:0:0:0:1]:8081", "expanded_v6");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, rejects_zero_address) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  AggregationManager manager(config);

  // 0.0.0.0 (unspecified, binds all interfaces)
  manager.add_discovered_peer("http://0.0.0.0:8081", "zero_addr");
  EXPECT_EQ(manager.peer_count(), 0u);

  // [::] (IPv6 unspecified)
  manager.add_discovered_peer("http://[::]:8081", "zero_v6");
  EXPECT_EQ(manager.peer_count(), 0u);
}

TEST(AggregationManager, rejects_ipv6_link_local) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  AggregationManager manager(config);

  // fe80:: link-local address
  manager.add_discovered_peer("http://[fe80::1]:8081", "link_local_v6");
  EXPECT_EQ(manager.peer_count(), 0u);
}

// =============================================================================
// max_discovered_peers limit
// =============================================================================

TEST(AggregationManager, max_discovered_peers_limits_dynamic_additions) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  config.max_discovered_peers = 3;
  AggregationManager manager(config);

  // Add 3 discovered peers (should all succeed)
  manager.add_discovered_peer("http://192.168.1.10:8081", "peer_a");
  manager.add_discovered_peer("http://192.168.1.11:8081", "peer_b");
  manager.add_discovered_peer("http://192.168.1.12:8081", "peer_c");
  EXPECT_EQ(manager.peer_count(), 3u);

  // 4th should be rejected
  manager.add_discovered_peer("http://192.168.1.13:8081", "peer_d");
  EXPECT_EQ(manager.peer_count(), 3u);
}

TEST(AggregationManager, max_discovered_peers_does_not_count_static_peers) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  config.max_discovered_peers = 2;

  // Add 2 static peers
  AggregationConfig::PeerConfig static1;
  static1.url = "http://10.0.0.1:8080";
  static1.name = "static_1";
  config.peers.push_back(static1);

  AggregationConfig::PeerConfig static2;
  static2.url = "http://10.0.0.2:8080";
  static2.name = "static_2";
  config.peers.push_back(static2);

  AggregationManager manager(config);
  EXPECT_EQ(manager.peer_count(), 2u);

  // Should still be able to add 2 discovered peers
  manager.add_discovered_peer("http://192.168.1.10:8081", "disc_1");
  manager.add_discovered_peer("http://192.168.1.11:8081", "disc_2");
  EXPECT_EQ(manager.peer_count(), 4u);

  // 3rd discovered peer exceeds limit
  manager.add_discovered_peer("http://192.168.1.12:8081", "disc_3");
  EXPECT_EQ(manager.peer_count(), 4u);
}

// =============================================================================
// Forward request path validation
// =============================================================================

TEST(AggregationManager, forward_rejects_non_api_path) {
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/internal/metrics";
  httplib::Response res;

  manager.forward_request("peer_0", req, res);

  EXPECT_EQ(res.status, 400);
  auto body_json = nlohmann::json::parse(res.body, nullptr, false);
  ASSERT_FALSE(body_json.is_discarded());
  EXPECT_EQ(body_json["error_code"], "invalid-request");
}

TEST(AggregationManager, forward_rejects_root_path) {
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/";
  httplib::Response res;

  manager.forward_request("peer_0", req, res);

  EXPECT_EQ(res.status, 400);
}

TEST(AggregationManager, forward_accepts_api_v1_path) {
  auto config = make_config(1);
  AggregationManager manager(config);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/components/abc/data";
  httplib::Response res;

  manager.forward_request("peer_0", req, res);

  // Should get 502 (peer unreachable), not 400 (path rejected)
  EXPECT_EQ(res.status, 502);
}

// A tree that changes shape when a link drops cannot be reasoned about: the
// same request gets a different answer depending on who happens to be
// reachable. What a peer DECLARED stays true while it is silent; what it merely
// discovered from a live graph does not, because nothing can observe that graph
// any more. These two tests pin both halves of that split.
namespace {

/// Mock peer serving one manifest-declared app and one runtime-discovered app.
void install_two_origin_apps(httplib::Server & svr) {
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get(R"(/api/v1/areas/([^/]+)/subareas)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "declared_app"}, {"name", "Declared"}, {"x-medkit", {{"source", "manifest"}}}});
    items.push_back({{"id", "discovered_app"}, {"name", "Discovered"}, {"x-medkit", {{"source", "runtime"}}}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/apps/([^/]+)/operations)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
}

const App * find_app(const std::vector<App> & apps, const std::string & id) {
  for (const auto & app : apps) {
    if (app.id == id) {
      return &app;
    }
  }
  return nullptr;
}

}  // namespace

TEST(AggregationManager, retains_declared_peer_entities_when_the_peer_goes_silent) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 1000;
  AggregationConfig::PeerConfig peer;
  peer.name = "silent_peer";

  int port = 0;
  {
    MockPeerServer mock;
    install_two_origin_apps(mock.server());
    port = mock.start();
    peer.url = "http://127.0.0.1:" + std::to_string(port);
    config.peers.push_back(peer);

    AggregationManager manager(config);
    manager.check_all_health();
    ASSERT_EQ(manager.healthy_peer_count(), 1u);

    auto live = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
    const App * declared = find_app(live.apps, "declared_app");
    const App * discovered = find_app(live.apps, "discovered_app");
    ASSERT_NE(declared, nullptr);
    ASSERT_NE(discovered, nullptr);
    EXPECT_EQ(declared->declared_source, "manifest") << "the peer's own origin was overwritten by peer:<name>";
    EXPECT_TRUE(declared->available);
    EXPECT_TRUE(discovered->available);

    // The peer stops answering: health goes false and the fetch fails.
    mock.stop();
    manager.check_all_health();
    ASSERT_EQ(manager.healthy_peer_count(), 0u);

    auto silent = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
    const App * retained = find_app(silent.apps, "declared_app");
    ASSERT_NE(retained, nullptr) << "a declared entity vanished when its peer went quiet";
    EXPECT_FALSE(retained->available) << "a retained entity must say it cannot be reached";
    EXPECT_FALSE(retained->is_online) << "a retained app is not observably running";
    EXPECT_EQ(find_app(silent.apps, "discovered_app"), nullptr)
        << "a runtime-discovered entity describes a graph this gateway can no longer observe";
  }
}

TEST(AggregationManager, retains_nothing_for_a_peer_that_never_answered) {
  // Never reachable means nothing was ever declared to us, so there is nothing
  // to keep asserting - the entity is absent, not unavailable.
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 200;
  AggregationConfig::PeerConfig peer;
  peer.url = "http://127.0.0.1:1";  // nothing listens here
  peer.name = "never_up";
  config.peers.push_back(peer);

  AggregationManager manager(config);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 0u);

  auto result = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  EXPECT_TRUE(result.apps.empty());
  EXPECT_TRUE(result.components.empty());
  EXPECT_TRUE(result.routing_table.empty());
}

// The ID a peer entity is served under when another peer declares the same ID.
namespace {

/// Mock peer declaring `apps`, `functions` and `components` (manifest source). `/apps` answers 500 while
/// `fail_apps` is set.
void install_declaring_peer(httplib::Server & svr, const nlohmann::json & apps, const nlohmann::json & functions,
                            const std::atomic<bool> & fail_apps,
                            const nlohmann::json & components = nlohmann::json::array()) {
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [components](const httplib::Request &, httplib::Response & res) {
    res.set_content(nlohmann::json({{"items", components}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/components/([^/]+))", [components](const httplib::Request & req, httplib::Response & res) {
    for (const auto & c : components) {
      if (c.value("id", "") == req.matches[1].str()) {
        res.set_content(c.dump(), "application/json");
        return;
      }
    }
    res.status = 404;
  });
  svr.Get(R"(/api/v1/components/([^/]+)/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [apps, &fail_apps](const httplib::Request &, httplib::Response & res) {
    if (fail_apps.load()) {
      res.status = 500;
      res.set_content(R"({"error_code":"internal-error","message":"x"})", "application/json");
      return;
    }
    res.set_content(nlohmann::json({{"items", apps}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/apps/([^/]+)/(operations|data))", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [functions](const httplib::Request &, httplib::Response & res) {
    res.set_content(nlohmann::json({{"items", functions}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/functions/([^/]+))", [functions](const httplib::Request & req, httplib::Response & res) {
    for (const auto & f : functions) {
      if (f.value("id", "") == req.matches[1].str()) {
        res.set_content(f.dump(), "application/json");
        return;
      }
    }
    res.status = 404;
  });
}

nlohmann::json declared(const std::string & id) {
  return nlohmann::json{{"id", id}, {"name", id}, {"x-medkit", {{"source", "manifest"}}}};
}

template <class Entity>
const Entity * find_by_id(const std::vector<Entity> & entities, const std::string & id) {
  for (const auto & e : entities) {
    if (e.id == id) {
      return &e;
    }
  }
  return nullptr;
}

AggregationConfig two_peer_config(int port_a, int port_b) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 2000;
  config.peers.push_back({"http://127.0.0.1:" + std::to_string(port_a), "peer_a"});
  config.peers.push_back({"http://127.0.0.1:" + std::to_string(port_b), "peer_b"});
  return config;
}

}  // namespace

TEST(AggregationManagerBareId, an_app_id_two_peers_declare_stays_with_the_same_peer_across_refreshes) {
  std::atomic<bool> a_fails{false};
  std::atomic<bool> b_fails{false};
  MockPeerServer a;
  MockPeerServer b;
  install_declaring_peer(a.server(), nlohmann::json::array({declared("camera")}), nlohmann::json::array(), a_fails);
  install_declaring_peer(b.server(), nlohmann::json::array({declared("camera")}), nlohmann::json::array(), b_fails);
  AggregationManager manager(two_peer_config(a.start(), b.start()));

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto first = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const App * camera = find_by_id(first.apps, "camera");
  ASSERT_NE(camera, nullptr);
  ASSERT_EQ(camera->source, "peer:peer_a");
  ASSERT_NE(find_by_id(first.apps, "peer_b__camera"), nullptr);

  // peer_a stays reachable; one read of its /apps fails.
  a_fails = true;
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto second = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  camera = find_by_id(second.apps, "camera");
  ASSERT_NE(camera, nullptr);
  EXPECT_EQ(camera->source, "peer:peer_a")
      << "App 'camera' moved to " << camera->source << " (routed to '" << camera->routed_to << "')";
  EXPECT_EQ(find_by_id(second.apps, "peer_a__camera"), nullptr) << "peer_a's camera was renamed peer_a__camera";
}

TEST(AggregationManagerBareId, a_cross_type_id_two_peers_declare_stays_with_the_same_peer_across_refreshes) {
  std::atomic<bool> a_fails{false};
  std::atomic<bool> b_fails{false};
  MockPeerServer a;
  MockPeerServer b;
  install_declaring_peer(a.server(), nlohmann::json::array({declared("x")}), nlohmann::json::array(), a_fails);
  install_declaring_peer(b.server(), nlohmann::json::array(), nlohmann::json::array({declared("x")}), b_fails);
  AggregationManager manager(two_peer_config(a.start(), b.start()));

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto first = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  ASSERT_NE(find_by_id(first.apps, "x"), nullptr);
  ASSERT_NE(find_by_id(first.functions, "peer_b__x"), nullptr);

  a_fails = true;
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto second = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  EXPECT_NE(find_by_id(second.apps, "x"), nullptr) << "peer_a's App 'x' is no longer served as 'x'";
  EXPECT_NE(find_by_id(second.functions, "peer_b__x"), nullptr) << "peer_b's Function is no longer peer_b__x";
  EXPECT_EQ(find_by_id(second.functions, "x"), nullptr) << "peer_b's Function took the id 'x'";
}

TEST(AggregationManagerBareId, a_component_merged_with_a_local_one_stays_merged_while_an_earlier_peer_is_replayed) {
  // peer_a's App `x` is served as peer_a__x, so it does not keep peer_b's Component off the local Component `x`.
  std::atomic<bool> a_fails{false};
  std::atomic<bool> b_fails{false};
  MockPeerServer a;
  MockPeerServer b;
  install_declaring_peer(a.server(), nlohmann::json::array({declared("x")}), nlohmann::json::array(), a_fails);
  install_declaring_peer(b.server(), nlohmann::json::array(), nlohmann::json::array(), b_fails,
                         nlohmann::json::array({declared("x")}));
  AggregationManager manager(two_peer_config(a.start(), b.start()));
  Component local;
  local.id = "x";
  local.name = "x";
  local.source = "manifest";
  const std::vector<Component> locals{local};

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto first = manager.fetch_and_merge_peer_entities({}, locals, {}, {});
  const Component * x = find_by_id(first.components, "x");
  ASSERT_NE(x, nullptr);
  ASSERT_EQ(x->routed_to, "peer_b");
  ASSERT_NE(find_by_id(first.apps, "peer_a__x"), nullptr);

  // peer_a stays reachable; one read of its /apps fails.
  a_fails = true;
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto second = manager.fetch_and_merge_peer_entities({}, locals, {}, {});
  x = find_by_id(second.components, "x");
  ASSERT_NE(x, nullptr);
  EXPECT_EQ(x->routed_to, "peer_b") << "Component 'x' is routed to '" << x->routed_to << "'";
  EXPECT_EQ(find_by_id(second.components, "peer_b__x"), nullptr) << "peer_b's Component was moved to peer_b__x";
  EXPECT_NE(find_by_id(second.apps, "peer_a__x"), nullptr) << "peer_a's App is no longer peer_a__x";
}

TEST(AggregationManagerBareId,
     a_component_merged_with_an_earlier_peers_one_stays_merged_while_another_earlier_peer_is_replayed) {
  std::atomic<bool> no_fail{false};
  std::atomic<bool> a_fails{false};
  MockPeerServer z;
  MockPeerServer a;
  MockPeerServer b;
  install_declaring_peer(z.server(), nlohmann::json::array(), nlohmann::json::array(), no_fail,
                         nlohmann::json::array({declared("x")}));
  install_declaring_peer(a.server(), nlohmann::json::array({declared("x")}), nlohmann::json::array(), a_fails);
  install_declaring_peer(b.server(), nlohmann::json::array(), nlohmann::json::array(), no_fail,
                         nlohmann::json::array({declared("x")}));
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 2000;
  config.peers.push_back({"http://127.0.0.1:" + std::to_string(z.start()), "peer_z"});
  config.peers.push_back({"http://127.0.0.1:" + std::to_string(a.start()), "peer_a"});
  config.peers.push_back({"http://127.0.0.1:" + std::to_string(b.start()), "peer_b"});
  AggregationManager manager(config);

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 3u);
  auto first = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const Component * x = find_by_id(first.components, "x");
  ASSERT_NE(x, nullptr);
  ASSERT_NE(std::find(x->contributors.begin(), x->contributors.end(), "peer:peer_b"), x->contributors.end());
  const std::string first_route = x->routed_to;
  ASSERT_NE(find_by_id(first.apps, "peer_a__x"), nullptr);

  a_fails = true;
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 3u);
  auto second = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  x = find_by_id(second.components, "x");
  ASSERT_NE(x, nullptr);
  EXPECT_NE(std::find(x->contributors.begin(), x->contributors.end(), "peer:peer_b"), x->contributors.end())
      << "peer_b no longer contributes to Component 'x'";
  EXPECT_EQ(x->routed_to, first_route) << "Component 'x' moved from '" << first_route << "' to '" << x->routed_to
                                       << "'";
  EXPECT_EQ(find_by_id(second.components, "peer_b__x"), nullptr) << "peer_b's Component was moved to peer_b__x";
  EXPECT_NE(find_by_id(second.apps, "peer_a__x"), nullptr) << "peer_a's App is no longer peer_a__x";
}

TEST(AggregationManagerBareId, a_prefixed_id_stays_with_its_peer_while_that_peer_is_replayed) {
  // Local Apps hold `camera` and `arm`, so peer_a's App `camera` and Component `arm` are served as peer_a__camera
  // and peer_a__arm, and peer_b's own App `peer_a__camera` and Component `peer_a__arm` are prefixed in turn.
  std::atomic<bool> a_fails{false};
  std::atomic<bool> b_fails{false};
  MockPeerServer a;
  MockPeerServer b;
  install_declaring_peer(a.server(), nlohmann::json::array({declared("camera")}), nlohmann::json::array(), a_fails,
                         nlohmann::json::array({declared("arm")}));
  install_declaring_peer(b.server(), nlohmann::json::array({declared("peer_a__camera")}), nlohmann::json::array(),
                         b_fails, nlohmann::json::array({declared("peer_a__arm")}));
  AggregationManager manager(two_peer_config(a.start(), b.start()));
  std::vector<App> locals;
  for (const char * id : {"camera", "arm"}) {
    App local;
    local.id = id;
    local.name = id;
    local.source = "manifest";
    locals.push_back(local);
  }

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto first = manager.fetch_and_merge_peer_entities({}, {}, locals, {});
  const App * pa = find_by_id(first.apps, "peer_a__camera");
  ASSERT_NE(pa, nullptr);
  ASSERT_EQ(pa->source, "peer:peer_a");
  ASSERT_NE(find_by_id(first.apps, "peer_b__peer_a__camera"), nullptr);
  const Component * pa_arm = find_by_id(first.components, "peer_a__arm");
  ASSERT_NE(pa_arm, nullptr);
  ASSERT_EQ(pa_arm->source, "peer:peer_a");
  ASSERT_NE(find_by_id(first.components, "peer_b__peer_a__arm"), nullptr);

  a_fails = true;
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto second = manager.fetch_and_merge_peer_entities({}, {}, locals, {});
  pa = find_by_id(second.apps, "peer_a__camera");
  ASSERT_NE(pa, nullptr) << "peer_a's App 'camera' is no longer served";
  EXPECT_EQ(pa->source, "peer:peer_a") << "peer_a__camera moved to " << pa->source;
  EXPECT_NE(find_by_id(second.apps, "peer_b__peer_a__camera"), nullptr)
      << "peer_b's App is no longer peer_b__peer_a__camera";
  pa_arm = find_by_id(second.components, "peer_a__arm");
  ASSERT_NE(pa_arm, nullptr) << "peer_a's Component 'arm' is no longer served";
  EXPECT_EQ(pa_arm->source, "peer:peer_a") << "peer_a__arm moved to " << pa_arm->source;
  EXPECT_NE(find_by_id(second.components, "peer_b__peer_a__arm"), nullptr)
      << "peer_b's Component is no longer peer_b__peer_a__arm";
}

// Discovered peers: a peer found over mDNS needs an address other than
// loopback, so these peers listen on every interface and are addressed by the
// first non-loopback IPv4 address of this host.
namespace {

std::string non_loopback_ipv4() {
  struct ifaddrs * interfaces = nullptr;
  std::string found;
  if (getifaddrs(&interfaces) != 0) {
    return found;
  }
  for (auto * it = interfaces; it != nullptr && found.empty(); it = it->ifa_next) {
    if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    std::array<char, INET_ADDRSTRLEN> text{};
    const auto * address = reinterpret_cast<const struct sockaddr_in *>(it->ifa_addr);
    if (inet_ntop(AF_INET, &address->sin_addr, text.data(), text.size()) != nullptr &&
        std::string(text.data()).rfind("127.", 0) != 0) {
      found = text.data();
    }
  }
  freeifaddrs(interfaces);
  return found;
}

/// A mock peer listening on every interface, stopped once.
class DiscoveredPeerServer {
 public:
  DiscoveredPeerServer() = default;
  ~DiscoveredPeerServer() {
    stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }
  DiscoveredPeerServer(const DiscoveredPeerServer &) = delete;
  DiscoveredPeerServer & operator=(const DiscoveredPeerServer &) = delete;
  DiscoveredPeerServer(DiscoveredPeerServer &&) = delete;
  DiscoveredPeerServer & operator=(DiscoveredPeerServer &&) = delete;

  httplib::Server & server() {
    return server_;
  }
  /// Starts listening and returns the URL a discovered peer is added with.
  std::string start(const std::string & ip) {
    const int port = server_.bind_to_any_port("0.0.0.0");
    thread_ = std::thread([this]() {
      server_.listen_after_bind();
    });
    server_.wait_until_ready();
    return "http://" + ip + ":" + std::to_string(port);
  }
  void stop() {
    if (!stop_issued_) {
      stop_issued_ = true;
      server_.stop();
    }
  }

 private:
  httplib::Server server_;
  std::thread thread_;
  bool stop_issued_{false};
};

}  // namespace

// A discovered peer keeps its first-seen place in the peer order, through an
// expiry and through a goodbye, so the bare ID it held comes back to it.
TEST(AggregationManagerBareId, a_discovered_peer_that_announces_again_gets_its_bare_id_back) {
  const std::string ip = non_loopback_ipv4();
  ASSERT_FALSE(ip.empty()) << "no non-loopback IPv4 address on this host";
  const std::atomic<bool> no_failure{false};
  DiscoveredPeerServer a;
  DiscoveredPeerServer b;
  DiscoveredPeerServer a_again;
  DiscoveredPeerServer a_third;
  for (auto * peer : {&a, &b, &a_again, &a_third}) {
    install_declaring_peer(peer->server(), nlohmann::json::array({declared("camera")}), nlohmann::json::array(),
                           no_failure);
  }
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 1000;
  config.discovered_peer_expiry_ms = 0;
  AggregationManager manager(config);
  manager.add_discovered_peer(a.start(ip), "d_a");
  manager.add_discovered_peer(b.start(ip), "d_b");
  ASSERT_EQ(manager.peer_count(), 2u);

  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto first = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const App * camera = find_by_id(first.apps, "camera");
  ASSERT_NE(camera, nullptr);
  ASSERT_EQ(camera->source, "peer:d_a");

  a.stop();
  manager.check_all_health();
  manager.expire_discovered_peers();
  ASSERT_EQ(manager.peer_count(), 1u) << "d_a was not removed";
  auto during = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  camera = find_by_id(during.apps, "camera");
  ASSERT_NE(camera, nullptr);
  ASSERT_EQ(camera->source, "peer:d_b");

  manager.add_discovered_peer(a_again.start(ip), "d_a");
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto back = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  camera = find_by_id(back.apps, "camera");
  ASSERT_NE(camera, nullptr);
  EXPECT_EQ(camera->source, "peer:d_a") << "after an expiry, 'camera' stays with " << camera->source;

  manager.remove_discovered_peer("d_a");
  manager.add_discovered_peer(a_third.start(ip), "d_a");
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto after_goodbye = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  camera = find_by_id(after_goodbye.apps, "camera");
  ASSERT_NE(camera, nullptr);
  EXPECT_EQ(camera->source, "peer:d_a") << "after a goodbye, 'camera' stays with " << camera->source;
}

// Past the slot limit a new name takes the newest slot no listed peer holds.
// The names seen first keep their slots, a listed one and one that said
// goodbye, so the early peer that comes back gets its bare ID back.
TEST(AggregationManagerBareId, an_early_peer_keeps_its_bare_id_through_fresh_names_past_the_slot_limit) {
  const std::string ip = non_loopback_ipv4();
  ASSERT_FALSE(ip.empty()) << "no non-loopback IPv4 address on this host";
  const std::atomic<bool> no_failure{false};
  DiscoveredPeerServer a;
  DiscoveredPeerServer b;
  DiscoveredPeerServer a_again;
  for (auto * peer : {&a, &b, &a_again}) {
    install_declaring_peer(peer->server(), nlohmann::json::array({declared("camera")}), nlohmann::json::array(),
                           no_failure);
  }
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 1000;
  config.max_discovered_peers = 3;
  config.max_discovered_peer_slots = 3;
  AggregationManager manager(config);
  manager.add_discovered_peer(a.start(ip), "d_a");
  manager.add_discovered_peer(b.start(ip), "d_b");
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto first = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const App * camera = find_by_id(first.apps, "camera");
  ASSERT_NE(camera, nullptr);
  ASSERT_EQ(camera->source, "peer:d_a");

  manager.remove_discovered_peer("d_a");
  for (size_t i = 0; i < 100; ++i) {
    const std::string name = "fresh_" + std::to_string(i);
    manager.add_discovered_peer("http://192.168.1.50:8081", name);
    manager.remove_discovered_peer(name);
  }
  ASSERT_EQ(manager.peer_count(), 1u);

  manager.add_discovered_peer(a_again.start(ip), "d_a");
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto back = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  camera = find_by_id(back.apps, "camera");
  ASSERT_NE(camera, nullptr);
  EXPECT_EQ(camera->source, "peer:d_a") << "'camera' stays with " << camera->source;
  EXPECT_NE(find_by_id(back.apps, "d_b__camera"), nullptr) << "d_b's App is not d_b__camera";
}

// A goodbye can arrive while a refresh is reading the peer. No real process
// can order the two, so the peer's read is held open until the goodbye is in.
TEST(AggregationManager, a_peer_removed_while_a_refresh_reads_it_leaves_no_declaration_behind) {
  const std::string ip = non_loopback_ipv4();
  ASSERT_FALSE(ip.empty()) << "no non-loopback IPv4 address on this host";
  std::promise<void> entered;
  std::promise<void> release;
  std::shared_future<void> released = release.get_future().share();
  std::atomic<bool> hold{true};
  DiscoveredPeerServer peer;
  auto & svr = peer.server();
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  for (const char * route : {"/api/v1/areas", "/api/v1/components"}) {
    svr.Get(route, [](const httplib::Request &, httplib::Response & res) {
      res.set_content(R"({"items":[]})", "application/json");
    });
  }
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(nlohmann::json({{"items", {declared("old_app")}}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/apps/([^/]+)/(operations|data))", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [&](const httplib::Request &, httplib::Response & res) {
    if (hold.exchange(false)) {
      entered.set_value();
      released.wait();
    }
    res.set_content(R"({"items":[]})", "application/json");
  });

  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 5000;
  AggregationManager manager(config);
  manager.add_discovered_peer(peer.start(ip), "d_a");
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);

  auto refresh = std::async(std::launch::async, [&manager]() {
    return manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  });
  ASSERT_EQ(entered.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
  manager.remove_discovered_peer("d_a");
  release.set_value();
  auto during = refresh.get();
  ASSERT_NE(find_by_id(during.apps, "old_app"), nullptr) << "precondition: the held read completed";

  // A peer of that name announces again and cannot be reached.
  test_support::RefusedPort refused;
  manager.add_discovered_peer("http://" + ip + ":" + std::to_string(refused.port()), "d_a");
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 0u);
  auto after = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  EXPECT_EQ(find_by_id(after.apps, "old_app"), nullptr) << "the removed peer's declaration was replayed";
}

// =============================================================================
// Peer ID rewrite of discovery responses
// =============================================================================

namespace {

/// peer_a's base URL: an absolute link is peer_a's entity URI on this origin only.
constexpr const char * kPeerAUrl = "http://peer:8080";

/// A cache that publishes what the merge did to peer_a's IDs: App `shared` and Area `zone` renamed, Component
/// `gone` dropped, and Component `keep` and App `other` served under peer_a's own ids.
ThreadSafeEntityCache & cache_with_peer_a_renames(ThreadSafeEntityCache & cache) {
  App app;
  app.id = "peer_a__shared";
  app.name = "peer_a__Shared";
  app.original_id = "shared";
  app.source = "peer:peer_a";
  app.contributors = {"peer:peer_a"};
  App other;
  other.id = "other";
  other.name = "Other";
  other.source = "peer:peer_a";
  other.contributors = {"peer:peer_a"};
  Area area;
  area.id = "peer_a__zone";
  area.name = "peer_a__Zone";
  area.original_id = "zone";
  area.source = "peer:peer_a";
  area.contributors = {"peer:peer_a"};
  Component keep;
  keep.id = "keep";
  keep.name = "Keep";
  keep.source = "peer:peer_a";
  keep.contributors = {"peer:peer_a"};
  PeerDrops dropped;
  dropped.components = {"gone"};
  std::vector<Area> areas{area};
  std::vector<Component> components{keep};
  std::vector<App> apps{app, other};
  auto index =
      std::make_shared<const PeerIdIndex>(make_peer_id_index(areas, components, apps, {}, {{"peer_a", dropped}}));
  cache.update_all(std::move(areas), std::move(components), std::move(apps), {}, {}, index);
  return cache;
}

}  // namespace

TEST(PeerIdRewrite, a_renamed_entity_takes_its_served_id_and_name) {
  ThreadSafeEntityCache cache;
  cache_with_peer_a_renames(cache);
  nlohmann::json body = {{"id", "shared"}, {"name", "Shared"}, {"type", "app"}};
  EXPECT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kRewritten);
  EXPECT_EQ(body["id"], "peer_a__shared");
  EXPECT_EQ(body["name"], "peer_a__Shared");
}

TEST(PeerIdRewrite, a_dropped_entity_is_removed_from_a_collection) {
  ThreadSafeEntityCache cache;
  cache_with_peer_a_renames(cache);
  nlohmann::json body = {{"items", {{{"id", "gone"}, {"type", "component"}}, {{"id", "keep"}, {"type", "component"}}}}};
  EXPECT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kRewritten);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "keep");
}

TEST(PeerIdRewrite, entity_uris_are_rewritten_only_when_they_start_with_the_api_prefix) {
  ThreadSafeEntityCache cache;
  cache_with_peer_a_renames(cache);
  nlohmann::json body = {{"self", "/api/v1/apps/shared/data"},
                         {"absolute", "http://peer:8080/api/v1/areas/zone"},
                         {"inside_text", "see /api/v1/apps/shared"},
                         {"after_other_prefix", "x/api/v1/apps/shared"}};
  EXPECT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kRewritten);
  EXPECT_EQ(body["self"], "/api/v1/apps/peer_a__shared/data");
  EXPECT_EQ(body["absolute"], "/api/v1/areas/peer_a__zone");
  EXPECT_EQ(body["inside_text"], "see /api/v1/apps/shared");
  EXPECT_EQ(body["after_other_prefix"], "x/api/v1/apps/shared");
}

TEST(PeerIdRewrite, relationship_ids_of_x_medkit_are_rewritten_and_references_to_dropped_entities_removed) {
  ThreadSafeEntityCache cache;
  cache_with_peer_a_renames(cache);
  nlohmann::json body = {{"x-medkit",
                          {{"parent_area_id", "zone"},
                           {"area", "zone"},
                           {"component_id", "gone"},
                           {"parentComponentId", "gone"},
                           {"dependsOn", {"gone", "keep"}},
                           {"hosts", {"shared", "gone"}}}}};
  EXPECT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kRewritten);
  const auto & xm = body["x-medkit"];
  EXPECT_EQ(xm["parent_area_id"], "peer_a__zone");
  EXPECT_EQ(xm["area"], "peer_a__zone");
  EXPECT_FALSE(xm.contains("component_id"));
  EXPECT_FALSE(xm.contains("parentComponentId"));
  EXPECT_EQ(xm["dependsOn"], nlohmann::json::array({"keep"}));
  EXPECT_EQ(xm["hosts"], nlohmann::json::array({"peer_a__shared"}));
}

TEST(PeerIdRewrite, a_body_that_names_nothing_renamed_keeps_its_ids) {
  ThreadSafeEntityCache cache;
  cache_with_peer_a_renames(cache);
  nlohmann::json body = {{"id", "other"}, {"type", "app"}, {"self", "/api/v1/apps/other"}};
  const auto before = body;
  // The ids stay as sent; the detail takes this gateway's provenance of the entity.
  auto expected = before;
  expected["x-medkit"] = {{"source", "peer:peer_a"}, {"contributors", {"peer:peer_a"}}};
  EXPECT_EQ(rewrite_to_served_ids(body, "peer_a", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kRewritten);
  EXPECT_EQ(body, expected);
  nlohmann::json no_peer = before;
  EXPECT_EQ(rewrite_to_served_ids(no_peer, "", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kUnchanged);
  EXPECT_EQ(no_peer, before);
}

TEST(PeerIdRewrite, a_body_nested_past_the_bound_is_reported_too_deep) {
  ThreadSafeEntityCache cache;
  cache_with_peer_a_renames(cache);
  nlohmann::json at_bound = "leaf";
  for (size_t i = 0; i < kMaxPeerJsonDepth; ++i) {
    at_bound = nlohmann::json::array({std::move(at_bound)});
  }
  nlohmann::json past_bound = nlohmann::json::array({at_bound});
  EXPECT_NE(rewrite_to_served_ids(at_bound, "peer_a", kPeerAUrl, cache.get_peer_id_index()), ServedIdRewrite::kTooDeep);
  EXPECT_EQ(rewrite_to_served_ids(past_bound, "peer_a", kPeerAUrl, cache.get_peer_id_index()),
            ServedIdRewrite::kTooDeep);
}

TEST(PeerIdRewrite, is_discovery_route_accepts_entity_details_and_relationship_collections_only) {
  EXPECT_TRUE(is_discovery_route("/api/v1/apps/x"));
  for (const char * relation :
       {"subareas", "components", "contains", "subcomponents", "hosts", "depends-on", "is-located-on", "belongs-to"}) {
    EXPECT_TRUE(is_discovery_route(std::string("/api/v1/areas/x/") + relation)) << relation;
  }
  EXPECT_TRUE(is_discovery_route("/api/v1/areas/x/hosts?limit=1"));
  EXPECT_FALSE(is_discovery_route("/api/v1/apps/x/data"));
  EXPECT_FALSE(is_discovery_route("/api/v1/health"));
}

TEST(PeerIdRewrite, judge_peer_json_counts_brackets_outside_strings) {
  auto nested = [](size_t depth) {
    return std::string(depth, '[') + std::string(depth, ']');
  };
  EXPECT_EQ(judge_peer_json(nested(4), 4), PeerJsonShape::kAcceptable);
  EXPECT_EQ(judge_peer_json(nested(5), 4), PeerJsonShape::kTooDeep);
  EXPECT_EQ(judge_peer_json(R"(["[[[[[[[["])", 4), PeerJsonShape::kAcceptable);
  // An escaped quote does not end the string.
  EXPECT_EQ(judge_peer_json(R"(["\"[[[[[[[["])", 4), PeerJsonShape::kAcceptable);
}

// =============================================================================
// Peer name
// =============================================================================

namespace {

/// Every log line of the process, for a test that waits on a warning.
class RecordingSink : public log::Sink {
 public:
  bool enabled(const std::string & /*logger*/, log::Level level) const override {
    return level >= log::Level::kWarn;
  }

  void write(const std::string & /*logger*/, log::Level /*level*/, std::string_view message,
             const log::Location & /*location*/) override {
    std::lock_guard<std::mutex> lock(mutex_);
    text_.append(message.data(), message.size());
    text_ += '\n';
  }

  std::string text() {
    std::lock_guard<std::mutex> lock(mutex_);
    return text_;
  }

 private:
  std::mutex mutex_;
  std::string text_;
};

}  // namespace

TEST(AggregationManager, a_static_peer_name_that_is_not_a_valid_entity_id_is_logged_at_startup) {
  auto sink = std::make_shared<RecordingSink>();
  log::set_sink(sink);
  AggregationConfig config;
  config.enabled = true;
  config.peers.push_back({"http://127.0.0.1:1", "arm.controller"});
  config.peers.push_back({"http://127.0.0.1:2", "valid_peer"});
  AggregationManager manager(config);
  log::set_sink(nullptr);

  EXPECT_EQ(manager.peer_count(), 2u);
  const auto text = sink->text();
  EXPECT_NE(text.find("peer name 'arm.controller' is not a valid entity ID"), std::string::npos) << text;
  EXPECT_NE(text.find("cannot be served"), std::string::npos) << text;
  EXPECT_EQ(text.find("valid_peer"), std::string::npos) << text;
}

// =============================================================================
// Retained declarations merged with the peers that still answer
// =============================================================================

namespace {

/// A peer declaring the given Areas, Components and Functions (all manifest).
/// Component and Function bodies are served as their detail; a Component with
/// `parentComponentId` is served under its parent's subcomponents route
/// instead of the top-level list. `fail_reads` makes /functions answer 500
/// while /health still answers. `answering` false makes every route answer 503,
/// /health included. The declaration may change while the server runs.
struct ScriptedPeer {
  std::mutex mutex;
  nlohmann::json areas = nlohmann::json::array();
  nlohmann::json components = nlohmann::json::array();
  nlohmann::json functions = nlohmann::json::array();
  std::atomic<bool> fail_reads{false};
  std::atomic<bool> answering{true};
};

nlohmann::json listed(const nlohmann::json & entity) {
  return {{"id", entity["id"]}, {"name", entity["name"]}, {"x-medkit", {{"source", "manifest"}}}};
}

void install_scripted_peer(httplib::Server & svr, ScriptedPeer & peer) {
  svr.set_pre_routing_handler([&peer](const httplib::Request &, httplib::Response & res) {
    if (peer.answering.load()) {
      return httplib::Server::HandlerResponse::Unhandled;
    }
    res.status = 503;
    return httplib::Server::HandlerResponse::Handled;
  });
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  svr.Get("/api/v1/areas", [&peer](const httplib::Request &, httplib::Response & res) {
    std::lock_guard<std::mutex> lock(peer.mutex);
    res.set_content(nlohmann::json({{"items", peer.areas}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/areas/([^/]+)/subareas)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [&peer](const httplib::Request &, httplib::Response & res) {
    std::lock_guard<std::mutex> lock(peer.mutex);
    nlohmann::json items = nlohmann::json::array();
    for (const auto & comp : peer.components) {
      if (!comp["x-medkit"].contains("parentComponentId")) {
        items.push_back(listed(comp));
      }
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/components/([^/]+)/subcomponents)",
          [&peer](const httplib::Request & req, httplib::Response & res) {
            std::lock_guard<std::mutex> lock(peer.mutex);
            nlohmann::json items = nlohmann::json::array();
            for (const auto & comp : peer.components) {
              if (comp["x-medkit"].value("parentComponentId", "") == req.matches[1].str()) {
                items.push_back(listed(comp));
              }
            }
            res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
          });
  svr.Get(R"(/api/v1/components/([^/]+))", [&peer](const httplib::Request & req, httplib::Response & res) {
    std::lock_guard<std::mutex> lock(peer.mutex);
    for (const auto & comp : peer.components) {
      if (comp["id"] == req.matches[1].str()) {
        res.set_content(comp.dump(), "application/json");
        return;
      }
    }
    res.status = 404;
    res.set_content(R"({"error_code":"entity-not-found","message":"no"})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [&peer](const httplib::Request &, httplib::Response & res) {
    if (peer.fail_reads.load()) {
      res.status = 500;
      return;
    }
    std::lock_guard<std::mutex> lock(peer.mutex);
    nlohmann::json items = nlohmann::json::array();
    for (const auto & func : peer.functions) {
      items.push_back(listed(func));
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/functions/([^/]+))", [&peer](const httplib::Request & req, httplib::Response & res) {
    std::lock_guard<std::mutex> lock(peer.mutex);
    for (const auto & func : peer.functions) {
      if (func["id"] == req.matches[1].str()) {
        res.set_content(func.dump(), "application/json");
        return;
      }
    }
    res.status = 404;
    res.set_content(R"({"error_code":"entity-not-found","message":"no"})", "application/json");
  });
}

nlohmann::json declared_area(const std::string & id) {
  return {{"id", id}, {"name", id}, {"x-medkit", {{"source", "manifest"}}}};
}

nlohmann::json declared_function(const std::string & id) {
  return {{"id", id}, {"name", id}, {"x-medkit", {{"source", "manifest"}}}};
}

AggregationConfig two_peer_config(const std::string & first, int first_port, const std::string & second,
                                  int second_port) {
  AggregationConfig config;
  config.enabled = true;
  config.timeout_ms = 2000;
  const std::vector<std::pair<std::string, int>> peers = {{first, first_port}, {second, second_port}};
  for (const auto & entry : peers) {
    AggregationConfig::PeerConfig peer;
    peer.name = entry.first;
    peer.url = "http://127.0.0.1:" + std::to_string(entry.second);
    config.peers.push_back(peer);
  }
  return config;
}

}  // namespace

// The Area and the Function a peer alone declared stay in the tree while it is
// silent, routed to it and marked unavailable.
TEST(AggregationManager, a_silent_peers_own_area_and_function_are_retained_as_unavailable) {
  ScriptedPeer x;
  x.areas.push_back(declared_area("zone"));
  x.functions.push_back(declared_function("fn"));
  MockPeerServer x_mock;
  install_scripted_peer(x_mock.server(), x);
  const int x_port = x_mock.start();

  AggregationManager manager(config_for("X", x_port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);
  auto live = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const Area * live_zone = find_entity(live.areas, "zone");
  const Function * live_fn = find_entity(live.functions, "fn");
  ASSERT_NE(live_zone, nullptr);
  ASSERT_NE(live_fn, nullptr);
  EXPECT_TRUE(live_zone->available);
  EXPECT_TRUE(live_fn->available);

  x_mock.stop();
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 0u);
  auto silent = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const Area * zone = find_entity(silent.areas, "zone");
  const Function * fn = find_entity(silent.functions, "fn");
  ASSERT_NE(zone, nullptr) << "the Area the peer declared left the tree";
  ASSERT_NE(fn, nullptr) << "the Function the peer declared left the tree";
  EXPECT_FALSE(zone->available);
  EXPECT_FALSE(fn->available);
  EXPECT_EQ(zone->routed_to, "X");
  EXPECT_EQ(fn->routed_to, "X");
}

// A peer that answers again is described by what it answers: the declaration
// retained while it was silent is not merged beside it, and the next silence
// retains the new declaration.
TEST(AggregationManager, a_peer_that_answers_again_replaces_the_declaration_retained_for_it) {
  ScriptedPeer x;
  x.areas.push_back(declared_area("old_zone"));
  x.functions.push_back(declared_function("old_fn"));
  MockPeerServer x_mock;
  install_scripted_peer(x_mock.server(), x);
  const int x_port = x_mock.start();

  AggregationManager manager(config_for("X", x_port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);
  manager.fetch_and_merge_peer_entities({}, {}, {}, {});

  x.answering.store(false);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 0u);
  auto silent = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  ASSERT_NE(find_entity(silent.areas, "old_zone"), nullptr);
  ASSERT_NE(find_entity(silent.functions, "old_fn"), nullptr);

  {
    std::lock_guard<std::mutex> lock(x.mutex);
    x.areas = nlohmann::json::array({declared_area("new_zone")});
    x.functions = nlohmann::json::array();
  }
  x.answering.store(true);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);
  auto back = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  EXPECT_EQ(find_entity(back.areas, "old_zone"), nullptr) << "the retained Area was merged beside the live answer";
  EXPECT_EQ(find_entity(back.functions, "old_fn"), nullptr)
      << "the retained Function was merged beside the live answer";
  const Area * new_zone = find_entity(back.areas, "new_zone");
  ASSERT_NE(new_zone, nullptr);
  EXPECT_TRUE(new_zone->available);

  x.answering.store(false);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 0u);
  auto silent_again = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  EXPECT_EQ(find_entity(silent_again.areas, "old_zone"), nullptr) << "an older declaration came back";
  const Area * retained = find_entity(silent_again.areas, "new_zone");
  ASSERT_NE(retained, nullptr) << "the declaration the peer answered with last is not retained";
  EXPECT_FALSE(retained->available);
}

// A parent Component this gateway declares is served here from the merged
// view, so it stays available while the peer merged into it is silent. The
// child the peer alone declared is that peer's and is marked.
TEST(AggregationManager, a_local_parent_component_stays_available_while_the_peer_merged_into_it_is_silent) {
  ScriptedPeer x;
  const nlohmann::json parent = {{"id", "P"}, {"name", "P"}, {"x-medkit", {{"source", "manifest"}}}};
  const nlohmann::json child = {
      {"id", "S"}, {"name", "S"}, {"x-medkit", {{"source", "manifest"}, {"parentComponentId", "P"}}}};
  x.components = nlohmann::json::array({parent, child});
  MockPeerServer x_mock;
  install_scripted_peer(x_mock.server(), x);
  const int x_port = x_mock.start();

  Component local_parent;
  local_parent.id = "P";
  local_parent.name = "P";
  local_parent.source = "manifest";

  AggregationManager manager(config_for("X", x_port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);
  auto live = manager.fetch_and_merge_peer_entities({}, {local_parent}, {}, {});
  ASSERT_NE(find_entity(live.components, "S"), nullptr);

  x_mock.stop();
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 0u);
  auto silent = manager.fetch_and_merge_peer_entities({}, {local_parent}, {}, {});
  const Component * p = find_entity(silent.components, "P");
  const Component * s = find_entity(silent.components, "S");
  ASSERT_NE(p, nullptr);
  ASSERT_NE(s, nullptr);
  EXPECT_TRUE(p->routed_to.empty()) << "a parent is served here, not by the peer; routed_to=" << p->routed_to;
  EXPECT_TRUE(p->available) << "the parent this gateway serves took the silent peer's reachability";
  EXPECT_EQ(s->routed_to, "X");
  EXPECT_FALSE(s->available);
}

// X is silent, and Z answers its health check but could not be read this
// refresh, so both are replayed. Z can still be reached, so the Area both
// declare is Z's to route and stays available.
TEST(AggregationManager, area_declared_by_a_silent_and_a_reachable_unread_peer_stays_available) {
  ScriptedPeer x;
  ScriptedPeer z;
  x.areas.push_back(declared_area("G"));
  z.areas.push_back(declared_area("G"));
  MockPeerServer z_mock;
  install_scripted_peer(z_mock.server(), z);
  const int z_port = z_mock.start();
  MockPeerServer x_mock;
  install_scripted_peer(x_mock.server(), x);
  const int x_port = x_mock.start();

  AggregationManager manager(two_peer_config("X", x_port, "Z", z_port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto live = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  ASSERT_NE(find_entity(live.areas, "G"), nullptr);

  x_mock.stop();
  z.fail_reads.store(true);
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u) << "Z must still answer its health check";
  auto mixed = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const Area * g = find_entity(mixed.areas, "G");
  ASSERT_NE(g, nullptr);
  EXPECT_TRUE(g->available) << "G is contributed by reachable peer Z and was marked unavailable; routed_to="
                            << g->routed_to;
}

// A Component shared by live Z (no Area) and silent X, where only X declared
// its Area A, tags and description. The replay of X yields the route to Z and
// still merges what X declared of the Component.
TEST(AggregationManager, replay_that_yields_a_component_keeps_what_the_silent_peer_declared_of_it) {
  ScriptedPeer x;
  ScriptedPeer z;
  x.areas.push_back(declared_area("A"));
  x.components.push_back({{"id", "C"},
                          {"name", "C"},
                          {"description", "declared by x"},
                          {"tags", {"x_tag"}},
                          {"x-medkit", {{"source", "manifest"}, {"area", "A"}}}});
  z.components.push_back({{"id", "C"}, {"name", "C"}, {"tags", {"z_tag"}}, {"x-medkit", {{"source", "manifest"}}}});
  MockPeerServer z_mock;
  install_scripted_peer(z_mock.server(), z);
  const int z_port = z_mock.start();
  MockPeerServer x_mock;
  install_scripted_peer(x_mock.server(), x);
  const int x_port = x_mock.start();

  AggregationManager manager(two_peer_config("Z", z_port, "X", x_port));
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 2u);
  auto live = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  const Component * before = find_entity(live.components, "C");
  ASSERT_NE(before, nullptr);
  ASSERT_EQ(before->area, "A") << "precondition: while both answer, C is placed in X's Area";
  ASSERT_NE(std::find(before->tags.begin(), before->tags.end(), "x_tag"), before->tags.end());
  ASSERT_EQ(before->description, "declared by x");

  x_mock.stop();
  manager.check_all_health();
  ASSERT_EQ(manager.healthy_peer_count(), 1u);
  auto silent = manager.fetch_and_merge_peer_entities({}, {}, {}, {});
  ASSERT_NE(find_entity(silent.areas, "A"), nullptr) << "X's Area A is retained";
  const Component * after = find_entity(silent.components, "C");
  ASSERT_NE(after, nullptr);
  EXPECT_EQ(after->routed_to, "Z") << "the yield itself: C stays routed to the live peer";
  EXPECT_TRUE(after->available);
  EXPECT_EQ(after->area, "A") << "C left Area A when X went silent, so /areas/A/components no longer lists it";
  EXPECT_NE(std::find(after->tags.begin(), after->tags.end(), "x_tag"), after->tags.end()) << "X's tag on C is gone";
  EXPECT_EQ(after->description, "declared by x") << "X's description of C is gone";
}
