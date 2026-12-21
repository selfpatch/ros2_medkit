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

#pragma once

#include "ros2_medkit_gateway/core/aggregation/peer_id_index.hpp"
#include "ros2_medkit_gateway/core/discovery/models/app.hpp"
#include "ros2_medkit_gateway/core/discovery/models/area.hpp"
#include "ros2_medkit_gateway/core/discovery/models/component.hpp"
#include "ros2_medkit_gateway/core/discovery/models/function.hpp"
#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/core/util/flat_hash_map.hpp"
#include "ros2_medkit_gateway/core/util/slot_store.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ros2_medkit_gateway {

/**
 * @brief Reference to an entity in the cache
 *
 * `index` is a stable SlotStore slot id (not a compacted vector position).
 */
struct EntityRef {
  SovdEntityType type{SovdEntityType::UNKNOWN};
  size_t index{0};
};

/**
 * @brief Topic information with direction
 */
struct TopicData {
  std::string name;       ///< Full topic path (e.g., "/sensor/temperature")
  std::string type;       ///< Message type (e.g., "std_msgs/msg/Float32")
  std::string direction;  ///< "publish" | "subscribe" | "both"
};

/// Changes observed in an existing grouping read between discovery refreshes.
/// Only paths already in the declaration can be affected. A live answer never
/// creates a new route or changes the owner of an existing one.
struct PeerCollectionChanges {
  using Paths = std::unordered_map<MemberRef, std::unordered_set<std::string>, MemberRefHash>;
  Paths withdrawn;
  Paths qualified;
  /// Complete live answers can also release a discovery-time qualification.
  Paths unqualified;
  /// New or changed topic copies reached by an existing member route.
  /// Indexed by member then by ROS topic, with the observed direction.
  std::unordered_map<std::string, std::unordered_map<std::string, std::string>> additional_topics;
  /// A peer can gain another contributor before the next refresh. Store
  /// the individuals from the same observation as the combined direction.
  struct BareTopic {
    std::string direction;
    std::vector<std::string> members;
    bool combined{false};
    /// The area itself serves a topic with no App inventory on this gateway.
    std::string area_peer{};

    bool includes(const std::string & member) const {
      return std::find(members.begin(), members.end(), member) != members.end();
    }

    bool operator==(const BareTopic & other) const {
      return direction == other.direction && members == other.members && combined == other.combined &&
             area_peer == other.area_peer;
    }
  };
  std::unordered_map<std::string, BareTopic> bare_topics;

  bool listed_in_bare_topic(const std::string & topic, const std::string & member) const {
    const auto it = bare_topics.find(topic);
    return it != bare_topics.end() && it->second.includes(member);
  }

  /// IDs by member and ROS path for operations absent at discovery.
  /// These identify a start route without inventing operation details.
  std::unordered_map<std::string, std::unordered_map<std::string, std::string>> additional_operations;
  /// New providers that can make a declared id ambiguous, indexed by
  /// short name, then by qualified id. Keep the ROS path for suggestions.
  std::unordered_map<std::string, std::unordered_map<std::string, std::string>> shared_operations;
  /// Invalidate cached documents only for a change to the link. Presence
  /// itself is recorded above independently of the local installation.
  bool restores_operation_link{false};
  /// A partial list provides positive evidence only, never withdrawals.
  bool positive_only{false};
  /// Filled only on a combined read, even when the last complete reply
  /// matched discovery and therefore needed no changes.
  std::unordered_set<std::string> confirmed_peers;
  uint64_t request{0};
  uint64_t declaration{0};
  bool carried{false};

  /// Assign the order before peer I/O. A late response cannot undo a
  /// later request that has already published its observation.
  static PeerCollectionChanges begin();

  bool empty() const {
    return withdrawn.empty() && qualified.empty() && unqualified.empty() && additional_topics.empty() &&
           bare_topics.empty() && shared_operations.empty() && !restores_operation_link;
  }

  bool excludes(const MemberRef & owner, const std::string & path) const {
    const auto it = withdrawn.find(owner);
    return it != withdrawn.end() && it->second.count(path) != 0u;
  }
};

enum class PeerCollection { Data, Operations };

/// One complete observation per responding gateway. An omitted or partial
/// peer cannot undo a different request's observation of that peer.
using PeerObservations = std::unordered_map<std::string, PeerCollectionChanges>;

/**
 * @brief Aggregated data (topics) result from entity hierarchy
 */
struct AggregatedData {
  std::vector<TopicData> topics;
  std::vector<std::string> source_ids;  ///< Entity IDs that contributed
  /// The type of each `source_ids` entry, at the same index: a Component and
  /// an App may share an id, and only the pair names one member.
  std::vector<SovdEntityType> source_types;
  /// Contributing members per topic name, for the items in `topics`.
  ///
  /// `source_ids` says which members contributed something; it does not say
  /// which member contributed WHICH item, and a caller holding one item id
  /// cannot recover the owner from it. A grouping that lists an item it cannot
  /// then address is the defect this exists to close.
  ///
  /// A list rather than one id, because a topic legitimately has more than one
  /// contributor: a topic published by one member and subscribed by another is
  /// merged into a single item with direction "both", so recording only the
  /// first would name a publisher for an item a subscriber also owns.
  ///
  /// The ids are App ids: topics are collected from Apps only.
  std::unordered_map<std::string, std::vector<std::string>> owners_by_topic;
  /// An area can also expose ROS topics from a component without an App.
  /// Such a component's own data route may belong to a plugin instead.
  std::unordered_map<std::string, std::vector<std::string>> area_component_topics;
  std::unordered_map<std::string, std::string> area_component_peers;
  std::string aggregation_level;  ///< "app" | "component" | "area" | "function"
  bool is_aggregated{false};      ///< true if collected from sub-entities

  /// Preserve the individual direction for a member-qualified document
  /// even when the bare topic combines several publishers and readers.
  std::unordered_map<std::string, std::unordered_map<std::string, std::string>> member_directions;
  std::unordered_map<std::string, std::string> peer_sources;
  /// Source advertised by a peer for Apps it forwards. Scoped to peer_sources.
  std::unordered_map<std::string, std::string> forwarded_sources;
  std::unordered_map<std::string, std::string> local_directions;
  PeerCollectionChanges peer_changes;
  bool peer_filtered_data{false};
  /// Area contributors that can list direct topics absent from discovery.
  std::unordered_set<std::string> possible_component_peers;

  bool hidden_by_owner() const {
    return peer_filtered_data && topics.empty() && peer_changes.additional_topics.empty() &&
           peer_changes.bare_topics.empty();
  }

  /// A subscriber on a different graph cannot make a local publisher writable.
  const std::string & bare_direction(const TopicData & topic) const {
    if (const auto live = peer_changes.bare_topics.find(topic.name); live != peer_changes.bare_topics.end()) {
      return live->second.direction;
    }
    const auto it = local_directions.find(topic.name);
    return it == local_directions.end() ? topic.direction : it->second;
  }

  void record_local_direction(const std::string & topic, const char * direction) {
    auto [role, added] = local_directions.emplace(topic, direction);
    if (!added && role->second != direction) {
      role->second = "both";
    }
  }

  void record_member_direction(const std::string & member, const std::string & topic, const char * direction) {
    auto [role, added] = member_directions[member].emplace(topic, direction);
    if (!added && role->second != direction) {
      role->second = "both";
    }
  }

  bool empty() const {
    return topics.empty();
  }
  size_t total_count() const {
    return topics.size();
  }
};

/// The kind of an operation: a ROS service or a ROS action.
enum class OperationKind { SERVICE, ACTION };

/**
 * @brief Aggregated operations result from entity hierarchy
 */
struct AggregatedOperations {
  /// The members that own each full ROS path of one kind of operation.
  ///
  /// See AggregatedData::owners_by_topic for why the collection-level
  /// `source_ids` is not enough. Two members exposing the same SHORT name at
  /// different paths are two items with an owner each - which is what lets a
  /// caller see that the short name, the id the HTTP API uses, is ambiguous.
  ///
  /// Each owner is named by its type and id: an App and a Component may share
  /// an id.
  struct PathOwners {
    /// The first member that owns each path.
    std::unordered_map<std::string, MemberRef> owner_by_path;
    /// The other members that expose a path of `owner_by_path`. Members on two
    /// gateways can each run an operation at one ROS path, on their own graph:
    /// the path is listed once, and each member's copy is its own operation,
    /// so its short name is ambiguous too.
    std::unordered_map<std::string, std::vector<MemberRef>> more_owners_by_path;
    /// Additional graphs can declare the same path with a different interface.
    std::unordered_map<std::string, std::unordered_map<MemberRef, std::string, MemberRefHash>> types_by_path;
  };

  std::vector<ServiceInfo> services;
  std::vector<ActionInfo> actions;
  std::vector<std::string> source_ids;  ///< Entity IDs that contributed
  /// The type of each `source_ids` entry, at the same index: a Component and
  /// an App may share an id, and only the pair names one member.
  std::vector<SovdEntityType> source_types;
  /// The owners of each path of `services`, and of `actions`. A service and an
  /// action may share one ROS path; each is its own operation, with its own
  /// owners.
  PathOwners service_owners;
  PathOwners action_owners;
  std::string aggregation_level;  ///< "app" | "component" | "area" | "function"
  bool is_aggregated{false};      ///< true if collected from sub-entities

  /// The serving app can require a path because it filtered another declaration.
  std::unordered_map<MemberRef, std::unordered_set<std::string>, MemberRefHash> peer_operation_paths;
  /// A leaf component can be declared by several peers but routed to only one.
  std::unordered_map<std::string, std::string> area_component_peers;
  /// Dispatch against the owner that supplied the operation snapshot.
  std::unordered_map<std::string, std::string> app_peers;
  std::optional<std::string> expected_peer(const MemberRef & member) const {
    if (member.type != SovdEntityType::APP && member.type != SovdEntityType::COMPONENT) {
      return std::nullopt;
    }
    const auto & routes = member.type == SovdEntityType::APP ? app_peers : area_component_peers;
    const auto route = routes.find(member.id);
    return route == routes.end() ? std::string{} : route->second;
  }
  PeerCollectionChanges peer_changes;
  bool peer_filtered_operations{false};
  /// Area contributors that can list direct operations absent from discovery.
  std::unordered_set<std::string> possible_component_peers;

  bool hidden_by_owner() const {
    return peer_filtered_operations && empty() && peer_changes.additional_operations.empty();
  }

  bool peer_requires_path(const MemberRef & member, const std::string & path) const {
    if (const auto live = peer_changes.unqualified.find(member);
        live != peer_changes.unqualified.end() && live->second.count(path)) {
      return false;
    }
    if (const auto live = peer_changes.qualified.find(member);
        live != peer_changes.qualified.end() && live->second.count(path)) {
      return true;
    }
    const auto it = peer_operation_paths.find(member);
    return it != peer_operation_paths.end() && it->second.count(path) != 0u;
  }

  /// Record `member` as an owner of the `kind` operation at `full_path`.
  void add_owner(OperationKind kind, const std::string & full_path, const MemberRef & member) {
    auto & owners = kind == OperationKind::SERVICE ? service_owners : action_owners;
    auto owner = owners.owner_by_path.find(full_path);
    if (owner == owners.owner_by_path.end()) {
      owners.owner_by_path.emplace(full_path, member);
      return;
    }
    if (owner->second == member) {
      return;
    }
    auto & more = owners.more_owners_by_path[full_path];
    if (std::find(more.begin(), more.end(), member) == more.end()) {
      more.push_back(member);
    }
  }

  void add_typed_owner(OperationKind kind, const std::string & path, const MemberRef & member,
                       const std::string & type) {
    add_owner(kind, path, member);
    auto & owners = kind == OperationKind::SERVICE ? service_owners : action_owners;
    if (owners.owner_by_path.at(path) != member) {
      owners.types_by_path[path].emplace(member, type);
    }
  }

  /// Use the selected graph's declaration from this same cache snapshot.
  template <class Operation>
  Operation for_owner(OperationKind kind, const Operation & op, const MemberRef & member) const {
    const auto & owners = kind == OperationKind::SERVICE ? service_owners : action_owners;
    if (auto types = owners.types_by_path.find(op.full_path); types != owners.types_by_path.end()) {
      if (auto type = types->second.find(member); type != types->second.end() && type->second != op.type) {
        return Operation{op.name, op.full_path, type->second, std::nullopt};
      }
    }
    return op;
  }

  /// Every member that owns the `kind` operation at `full_path`, the first
  /// owner first. Empty for an entity that exposes its own operations.
  std::vector<MemberRef> owners_of(OperationKind kind, const std::string & full_path) const {
    const auto & owners = kind == OperationKind::SERVICE ? service_owners : action_owners;
    std::vector<MemberRef> result;
    if (auto owner = owners.owner_by_path.find(full_path); owner != owners.owner_by_path.end()) {
      result.push_back(owner->second);
    }
    if (auto more = owners.more_owners_by_path.find(full_path); more != owners.more_owners_by_path.end()) {
      result.insert(result.end(), more->second.begin(), more->second.end());
    }
    return result;
  }

  bool empty() const {
    return services.empty() && actions.empty();
  }
  size_t total_count() const {
    return services.size() + actions.size();
  }
};

/**
 * @brief Node info for configuration aggregation
 */
struct NodeConfigInfo {
  std::string node_fqn;   ///< Fully qualified node name
  std::string app_id;     ///< Source app ID
  std::string entity_id;  ///< Owning entity ID (app/component/area)
};

/**
 * @brief Aggregated configurations (node FQNs) result from entity hierarchy
 *
 * Unlike data/operations which store actual values, configurations stores
 * the list of ROS 2 nodes whose parameters should be queried. This is because
 * parameters are owned by nodes, and aggregated entities need to iterate
 * over all child nodes.
 */
struct AggregatedConfigurations {
  std::vector<NodeConfigInfo> nodes;    ///< Nodes to query for parameters
  std::vector<std::string> source_ids;  ///< Entity IDs that contributed
  std::string aggregation_level;        ///< "app" | "component" | "area" | "function"
  bool is_aggregated{false};            ///< true if collected from sub-entities

  bool empty() const {
    return nodes.empty();
  }
  size_t node_count() const {
    return nodes.size();
  }
};

/**
 * @brief Cache statistics
 */
struct EntityCacheStats {
  size_t area_count{0};       ///< Live areas
  size_t component_count{0};  ///< Live components
  size_t app_count{0};        ///< Live apps
  size_t function_count{0};   ///< Live functions
  size_t total_operations{0};
  size_t capacity{0};        ///< Configured reserve capacity (0 = lazy growth)
  bool grew{false};          ///< true if any backing store/index reallocated since reserve()
  uint64_t generation{0};    ///< Current cache generation counter
  size_t overflow_count{0};  ///< Number of reconcile cycles that triggered a structural grow
  std::chrono::system_clock::time_point last_update;
};

/**
 * @brief Thread-safe, index-optimized cache for SOVD entities
 *
 * Design principles:
 * 1. Primary storage in vectors (cache-friendly, predictable memory)
 * 2. Hash indexes for O(1) lookup by ID
 * 3. Relationship indexes for O(1) aggregation queries
 * 4. Reader-writer lock for concurrent access
 * 5. Batch updates to minimize lock contention
 *
 * Thread Safety:
 * - Multiple readers can access concurrently (shared lock)
 * - Writers get exclusive access (unique lock)
 * - Readers never block each other
 * - Writers block all readers and other writers
 *
 * Usage:
 * - Discovery thread calls update_*() methods (writer)
 * - HTTP handlers call get_*() methods (reader)
 */
class ThreadSafeEntityCache {
 public:
  ThreadSafeEntityCache() = default;

  /// Construct with all stores, indexes and scratch buffers pre-reserved for
  /// `capacity` entities. Steady-state updates below this size cause no
  /// structural reallocation. `capacity == 0` is equivalent to the default
  /// constructor (lazy growth from empty).
  explicit ThreadSafeEntityCache(size_t capacity);

  /// Reserve every backing store, every index/relationship map, and the
  /// reconcile scratch buffers for `capacity` entities. Idempotent; safe to
  /// call on a populated cache (only grows the backing arrays).
  void reserve(size_t capacity);

  // =========================================================================
  // Writer methods (exclusive lock) - called by discovery thread
  // =========================================================================

  /**
   * @brief Atomic batch update of all entities
   *
   * This is the preferred update method as it:
   * 1. Minimizes lock hold time
   * 2. Ensures readers never see partial state
   * 3. Rebuilds all indexes in one pass
   *
   * @param areas All discovered areas
   * @param components All discovered components
   * @param apps All discovered apps
   * @param functions All discovered functions
   * @param node_to_app Node FQN to app entity ID mapping from linking result (optional)
   * @param peer_ids What the aggregation merge renamed and dropped of each peer's
   *        entities (optional). Published under the same lock as the entities, so
   *        it is always of their generation; replaced on every call, nullptr
   *        meaning nothing was renamed or dropped.
   */
  void update_all(std::vector<Area> areas, std::vector<Component> components, std::vector<App> apps,
                  std::vector<Function> functions, std::unordered_map<std::string, std::string> node_to_app = {},
                  std::shared_ptr<const PeerIdIndex> peer_ids = nullptr);

  /// The peer ID index published by the last update_all, or nullptr. One
  /// snapshot answers every lookup a reader makes from one generation.
  std::shared_ptr<const PeerIdIndex> get_peer_id_index() const;

  /**
   * @brief Incremental update for single entity type
   *
   * Use sparingly - prefer update_all() for full refresh.
   * Each call acquires exclusive lock and rebuilds relevant indexes.
   */
  void update_areas(std::vector<Area> areas);
  void update_components(std::vector<Component> components);
  void update_apps(std::vector<App> apps);
  void update_functions(std::vector<Function> functions);

  /**
   * @brief Update cached topic type mapping
   *
   * Called during cache refresh to cache topic name -> message type mapping.
   * This avoids expensive ROS graph queries on every /data request.
   *
   * @param topic_types Map of topic name to message type
   */
  void update_topic_types(std::unordered_map<std::string, std::string> topic_types);

  // =========================================================================
  // Reader methods (shared lock) - called by HTTP handlers
  // =========================================================================

  /// Capture the logical cache contents and their generation under one shared
  /// lock. The returned cache is read-only and independent of later updates;
  /// the existing lookup and aggregation methods work on it unchanged.
  /// Copies only live entities and maps, not the writer's reserved storage or
  /// reconcile scratch space. Its storage statistics describe the copy.
  [[nodiscard]] std::unique_ptr<const ThreadSafeEntityCache> snapshot() const;

  // --- List all entities (returns copy) ---
  std::vector<Area> get_areas() const;
  std::vector<Component> get_components() const;
  std::vector<App> get_apps() const;
  std::vector<Function> get_functions() const;

  // --- Get single entity by ID (O(1) lookup) ---
  std::optional<Area> get_area(const std::string & id) const;
  std::optional<Component> get_component(const std::string & id) const;
  std::optional<App> get_app(const std::string & id) const;
  std::optional<Function> get_function(const std::string & id) const;

  /// Read routing facts without copying a member's inventory for each item.
  struct MemberStatus {
    std::string source;
    bool available{true};
    bool forwarded_by_peer{false};
    bool in_peer_group{true};
  };
  MemberStatus get_member_status(const MemberRef & member, const MemberRef & group = {},
                                 PeerCollection collection = PeerCollection::Data) const;

  /// Atomic snapshot of an App together with its parent Component and Area.
  ///
  /// Three sequential get_app/get_component/get_area calls each acquire a
  /// fresh shared_lock and a writer refresh can advance the generation
  /// between them, so handlers that traverse App -> Component -> Area can
  /// observe a mixed-generation view (e.g. app from gen N, component from
  /// N+1, area from N). This helper resolves the chain under a single
  /// shared_lock so the result is internally consistent.
  ///
  /// `app` is empty if `app_id` is not in the cache. `component` is empty if
  /// the app has no `component_id` or the referenced component is missing.
  /// `area` is empty if the component has no `area` or the referenced area
  /// is missing. The two latter cases are distinguishable from "no parent"
  /// because `app.component_id` / `component.area` remain set on the
  /// returned models.
  struct AppLinksSnapshot {
    std::optional<App> app;
    std::optional<Component> component;
    std::optional<Area> area;
  };
  AppLinksSnapshot get_app_with_links(const std::string & id) const;

  /// Atomic snapshot of an App together with its declared `depends_on` apps.
  ///
  /// `handle_app_depends_on` iterates `app.depends_on` and resolves each id
  /// via `get_app()` - one shared_lock per dependency. A writer refresh can
  /// land between the app fetch and any of the per-dependency fetches, so a
  /// 5-dependency app can return 5 apps from 5 different cache generations.
  /// This helper takes a single shared_lock and returns the app together
  /// with every dependency resolved in the same generation.
  ///
  /// `app` is empty if `app_id` is not in the cache. `dependencies` lists
  /// every entry in `app->depends_on` in declaration order; the optional is
  /// empty when the referenced dependency cannot be resolved (broken ref).
  struct AppDependenciesSnapshot {
    std::optional<App> app;
    std::vector<std::pair<std::string, std::optional<App>>> dependencies;
  };
  AppDependenciesSnapshot get_app_with_dependencies(const std::string & id) const;

  // --- Check existence (O(1)) ---
  bool has_area(const std::string & id) const;
  bool has_component(const std::string & id) const;
  bool has_app(const std::string & id) const;
  bool has_function(const std::string & id) const;
  /// The entity of `type` with this id exists. False for SERVER and UNKNOWN.
  bool has_entity(SovdEntityType type, const std::string & id) const;
  /// The types of the entities that hold this id, in the order Component, App,
  /// Area, Function. Read under one shared_lock, so from one cache generation.
  std::vector<SovdEntityType> entity_types_of(const std::string & id) const;

  // --- Topic type lookup (O(1)) ---
  /**
   * @brief Get cached message type for a topic
   * @param topic_name Full topic path (e.g., "/sensor/temperature")
   * @return Message type string, or empty if not cached
   */
  std::string get_topic_type(const std::string & topic_name) const;

  // --- Node-to-app mapping (for trigger entity resolution) ---
  /**
   * @brief Get the node FQN to app entity ID mapping
   *
   * Used by trigger subscribers to resolve ROS 2 node FQNs to manifest
   * entity IDs. The mapping is populated from the linking result during
   * cache refresh.
   *
   * @return Map of node FQN -> app entity ID (empty if no linking available)
   */
  std::unordered_map<std::string, std::string> get_node_to_app() const;

  /// Look up a single node FQN to app entity ID mapping (shared lock, no map copy)
  std::string resolve_node_to_app(const std::string & node_fqn) const;

  // =========================================================================
  // Relationship queries (O(1) via indexes)
  // =========================================================================

  /**
   * @brief Get Apps hosted on a Component
   * @return Vector of App IDs (empty if component not found)
   */
  std::vector<std::string> get_apps_for_component(const std::string & component_id) const;

  /**
   * @brief Get Components in an Area
   * @return Vector of Component IDs (empty if area not found)
   */
  std::vector<std::string> get_components_for_area(const std::string & area_id) const;

  /**
   * @brief Get Apps implementing a Function
   * @return Vector of App IDs (empty if function not found)
   */
  std::vector<std::string> get_apps_for_function(const std::string & function_id) const;

  /**
   * @brief Get subareas of an Area
   * @return Vector of Area IDs (empty if area not found or no subareas)
   */
  std::vector<std::string> get_subareas(const std::string & area_id) const;

  /// Entity ids that contribute the resources of `entity_id`.
  ///
  /// A grouping entity - an Area, a Function, or a Component with children -
  /// has no resources of its own beyond what its members provide, so resolving
  /// an item to its owner and listing the grouping's items must walk the same
  /// graph. This is that walk, and it is the only one: the per-collection walks
  /// that predate it disagree about subareas, about Function hosts that are
  /// Components, and about whether a parent Component has children at all.
  ///
  /// A Component is included in its own member list because, unlike an Area or
  /// a Function, it can expose services and actions directly.
  ///
  /// An App is a leaf and returns just itself, so a caller does not have to
  /// special-case the non-grouping kinds.
  ///
  /// Cycles in the parent graph terminate: parents are only checked for
  /// existence when a manifest is validated, not for acyclicity.
  ///
  /// Each member is named by its type and id: an App and a Component sharing
  /// an id are two members.
  std::vector<MemberRef> get_members(SovdEntityType type, const std::string & entity_id) const;

  // =========================================================================
  // Aggregation methods (uses relationship indexes)
  // =========================================================================

  /**
   * @brief Aggregate operations for an App (no aggregation, returns own ops)
   */
  AggregatedOperations get_app_operations(const std::string & app_id) const;

  /**
   * @brief Aggregate operations for a Component
   *
   * Returns: Component's own operations + all operations from hosted Apps.
   * Deduplicates by operation full_path.
   */
  AggregatedOperations get_component_operations(const std::string & component_id) const;

  /**
   * @brief Aggregate operations for an Area (x-medkit extension)
   *
   * Returns: All operations from all Components in the Area.
   * Recursive through Component→App hierarchy.
   *
   * Note: This is a ros2_medkit extension. SOVD spec doesn't allow
   * Area to have resource collections.
   */
  AggregatedOperations get_area_operations(const std::string & area_id) const;

  /**
   * @brief Aggregate operations for a Function
   *
   * Returns: All operations from all Apps implementing this Function.
   */
  AggregatedOperations get_function_operations(const std::string & function_id) const;

  // =========================================================================
  // Data aggregation methods (uses relationship indexes)
  // =========================================================================

  /**
   * @brief Aggregate data (topics) for the entity of `type` named `entity_id`
   *
   * Works for all entity types: topics of the entity and its children. The
   * entity is named by its type and id, as a route names it: an Area and a
   * Function may share an id, so there is no lookup by id alone.
   *
   * @return AggregatedData with topics, or empty if the entity is not found
   */
  AggregatedData get_entity_data(SovdEntityType type, const std::string & entity_id) const;

  /**
   * @brief Aggregate data (topics) for an App
   */
  AggregatedData get_app_data(const std::string & app_id) const;

  /**
   * @brief Aggregate data (topics) for a Component
   *
   * Returns: Component's own topics + all topics from hosted Apps.
   */
  AggregatedData get_component_data(const std::string & component_id) const;

  /**
   * @brief Aggregate data (topics) for an Area
   *
   * Returns: All topics from all Components in the Area.
   */
  AggregatedData get_area_data(const std::string & area_id) const;

  /**
   * @brief Aggregate data (topics) for a Function
   *
   * Returns: All topics from all Apps implementing this Function.
   */
  AggregatedData get_function_data(const std::string & function_id) const;

  // =========================================================================
  // Configuration aggregation methods (collects node FQNs for parameter access)
  // =========================================================================

  /**
   * @brief Aggregate configurations (node FQNs) for the entity of `type` named `entity_id`
   *
   * Works for all entity types. For Apps, returns the single bound node. For
   * Components/Areas/Functions, aggregates all child app nodes. Named by type
   * and id; see get_entity_data.
   *
   * @return AggregatedConfigurations with node FQNs, or empty if the entity is not found
   */
  AggregatedConfigurations get_entity_configurations(SovdEntityType type, const std::string & entity_id) const;

  /**
   * @brief Get configurations for an App (returns its single bound node)
   */
  AggregatedConfigurations get_app_configurations(const std::string & app_id) const;

  /**
   * @brief Aggregate configurations for a Component
   *
   * Returns: All node FQNs from hosted Apps.
   */
  AggregatedConfigurations get_component_configurations(const std::string & component_id) const;

  /**
   * @brief Aggregate configurations for an Area
   *
   * Returns: All node FQNs from all Components in the Area.
   */
  AggregatedConfigurations get_area_configurations(const std::string & area_id) const;

  /**
   * @brief Aggregate configurations for a Function
   *
   * Returns: All node FQNs from all Apps implementing this Function.
   */
  AggregatedConfigurations get_function_configurations(const std::string & function_id) const;

  // =========================================================================
  // Operation lookup (O(1) via operation index)
  // =========================================================================

  /**
   * @brief Find which entity owns an operation by full path
   * @param operation_path e.g., "/nav2/navigate_to_pose"
   * @return EntityRef if found
   */
  std::optional<EntityRef> find_operation_owner(const std::string & operation_path) const;

  // =========================================================================
  // Diagnostics
  // =========================================================================

  /**
   * @brief Get cache statistics
   */
  EntityCacheStats get_stats() const;

  /**
   * @brief Validate internal consistency
   *
   * Checks:
   * 1. All indexes point to valid vector entries
   * 2. Relationship indexes are consistent
   * 3. No duplicate IDs within entity type
   *
   * @return Empty string if valid, error message otherwise
   */
  std::string validate() const;

  /**
   * @brief Get last update timestamp
   */
  std::chrono::system_clock::time_point get_last_update() const;

  /**
   * @brief Get the current generation counter
   *
   * The generation counter advances ONLY when a mutation actually changes the
   * cache contents. This gate applies to every mutator (update_all, the
   * per-type update_* methods, and update_topic_types): a no-op call (e.g.,
   * update_all with the same entity set, or update_topic_types with an
   * unchanged topic map) does NOT bump the generation.
   *
   * Consumers use the generation to detect when cached derived data
   * (e.g., OpenAPI specs) is stale and needs regeneration. Because the counter
   * is gated on actual changes, polling it is cheap on a stable graph.
   */
  uint64_t generation() const;

  /// Tie the request to the declarations and routes used before peer I/O.
  PeerCollectionChanges begin_peer_collection(const std::shared_ptr<const PeerIdIndex> & merge) const;

  /// Read the last complete changes for peers that did not fully answer.
  PeerCollectionChanges retained_peer_changes(const std::shared_ptr<const PeerIdIndex> & merge, const MemberRef & group,
                                              PeerCollection collection,
                                              const std::unordered_set<std::string> & answered,
                                              uint64_t declaration = 0) const;

  /// Apply only while the same declarations select the contributing peers.
  void observe_peer_collection(const std::shared_ptr<const PeerIdIndex> & merge, const MemberRef & group,
                               PeerCollection collection, PeerObservations observations) const;

 private:
  mutable std::shared_mutex mutex_;

  // Generation counter - advances only when a mutation changes the cache.
  mutable std::atomic<uint64_t> generation_{0};
  uint64_t declaration_{1};
  using PeerChanges = std::unordered_map<MemberRef, PeerObservations, MemberRefHash>;
  mutable PeerChanges data_changes_;
  mutable PeerChanges operation_changes_;
  bool same_area_component_owner(const std::shared_ptr<const PeerIdIndex> & previous, const MemberRef & group,
                                 const std::string & peer, const std::string & member,
                                 PeerCollection collection = PeerCollection::Data) const;
  AggregatedData area_declaration_locked(const std::string & area_id) const;
  bool reconcile_area_routes(const std::shared_ptr<const PeerIdIndex> & previous, const MemberRef & group,
                             const std::string & peer, const PeerCollectionChanges & observed,
                             PeerCollectionChanges & retained) const;

  // Primary storage: stable-slot object pools (slots never shift on free).
  SlotStore<Area> areas_;
  SlotStore<Component> components_;
  SlotStore<App> apps_;
  SlotStore<Function> functions_;

  // Timestamp
  std::chrono::system_clock::time_point last_update_;

  // What the aggregation merge renamed and dropped, of the same generation as the entities.
  std::shared_ptr<const PeerIdIndex> peer_id_index_;

  // Primary indexes (ID -> stable slot id)
  FlatHashMap<std::string, uint32_t> area_index_;
  FlatHashMap<std::string, uint32_t> component_index_;
  FlatHashMap<std::string, uint32_t> app_index_;
  FlatHashMap<std::string, uint32_t> function_index_;

  // Relationship indexes (parent ID -> child slot ids)
  FlatHashMap<std::string, std::vector<uint32_t>> component_to_apps_;
  FlatHashMap<std::string, std::vector<uint32_t>> component_to_subcomponents_;
  FlatHashMap<std::string, std::vector<uint32_t>> area_to_components_;
  FlatHashMap<std::string, std::vector<uint32_t>> area_to_subareas_;
  FlatHashMap<std::string, std::vector<uint32_t>> function_to_apps_;
  FlatHashMap<std::string, std::vector<uint32_t>> function_to_components_;

  // Operation index (operation full_path -> owning entity)
  FlatHashMap<std::string, EntityRef> operation_index_;

  // Topic type cache (topic name -> message type) - refreshed periodically
  FlatHashMap<std::string, std::string> topic_type_cache_;

  // Node FQN -> app entity ID mapping from linking result (for trigger entity resolution)
  FlatHashMap<std::string, std::string> node_to_app_;

  // Reconcile scratch buffers (reserved alongside the stores). seen_ marks which
  // live slots were re-seen during a reconcile pass; dead_ids_ collects ids of
  // slots to free (collected before mutating to avoid invalidating iteration);
  // patch_dead_ collects map keys to erase. Pre-reserved so steady-state
  // reconcile does not allocate; seen_ only ever resize()s on the grow path.
  std::vector<uint8_t> seen_;
  std::vector<std::string> dead_ids_;
  std::vector<std::string> patch_dead_;

  // Configured reserve capacity (0 = lazy growth from empty).
  size_t capacity_{0};
  // Sticky "any backing store/index reallocated since reserve()" flag, folded
  // from the container grew() flags by refresh_grew() (which clears them).
  bool grew_{false};
  // Count of reconcile cycles that triggered a fresh structural grow.
  size_t overflow_count_{0};

  // Internal helpers (called under lock). Primary id->slot indexes are kept up
  // to date incrementally by reconcile(); only the derived relationship and
  // operation indexes are rebuilt wholesale (cheap, slot-based) after a change.
  void rebuild_relationship_indexes();
  void rebuild_operation_index();

  /// In-place incremental reconcile of one store against `incoming` (move-from).
  /// Reuses `store`/`index`: only allocates/frees slots that actually change.
  /// Returns true if any slot was assigned, allocated, or freed (i.e. the live
  /// set or any payload changed). Duplicate ids within `incoming` collapse to
  /// last-wins in a single slot. Uses the member scratch buffers `seen_` /
  /// `dead_ids_` so there is no per-call heap allocation in steady state.
  template <typename T>
  bool reconcile(SlotStore<T> & store, FlatHashMap<std::string, uint32_t> & index, std::vector<T> && incoming);

  /// In-place incremental patch of a string-valued map against `incoming`
  /// (move-from). Erases keys absent from `incoming`, updates changed values,
  /// inserts new keys, leaves unchanged keys untouched. Returns true iff the
  /// map content changed. Uses the member scratch buffer `patch_dead_`.
  bool patch_map(FlatHashMap<std::string, std::string> & map, std::unordered_map<std::string, std::string> && incoming);

  /// Fold each backing container's transient `grew()` flag into the cached
  /// `grew_` member and clear the container flags. Increments `overflow_count_`
  /// once whenever a new grow happened since the last refresh. Because this
  /// clears the container flags, `get_stats()` must report the cached members.
  void refresh_grew();

  // Aggregation helpers (called under shared lock); slot ids guarded with is_live.
  // A path is listed once per kind: a service and an action may share it.
  /// Select only the hosting peer's apps before resolving duplicate item IDs.
  std::vector<uint32_t> routed_apps(const Component & component) const;
  void collect_operations_from_apps(const std::vector<uint32_t> & app_slots,
                                    std::unordered_set<std::string> & seen_service_paths,
                                    std::unordered_set<std::string> & seen_action_paths, AggregatedOperations & result,
                                    bool use_peer_ids = false) const;
  void collect_operations_from_component(uint32_t comp_slot, std::unordered_set<std::string> & seen_service_paths,
                                         std::unordered_set<std::string> & seen_action_paths,
                                         AggregatedOperations & result) const;

  // Data aggregation helpers (called under shared lock); slot ids guarded with is_live.
  void collect_topics_from_app(uint32_t app_slot, std::unordered_set<std::string> & seen_topics,
                               AggregatedData & result) const;
  void collect_topics_from_apps(const std::vector<uint32_t> & app_slots, std::unordered_set<std::string> & seen_topics,
                                AggregatedData & result) const;
  void collect_topics_from_component(uint32_t comp_slot, std::unordered_set<std::string> & seen_topics,
                                     AggregatedData & result) const;
};

}  // namespace ros2_medkit_gateway
