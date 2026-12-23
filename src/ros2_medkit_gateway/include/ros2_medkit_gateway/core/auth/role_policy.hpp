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

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "ros2_medkit_gateway/core/auth/auth_config.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"

namespace ros2_medkit_gateway {

namespace auth {

/// One registered route as the policy sees it.
struct RouteShape {
  std::string method;                // "GET" | "POST" | "PUT" | "DELETE"
  std::string openapi_path;          // "/apps/{app_id}/data/{data_id}", no API prefix
  std::string regex_path;            // the cpp-httplib pattern, no API prefix
  std::optional<UserRole> min_role;  // nullopt for a public route
};

enum class AddressKind { kUnknown, kServer, kEntityList, kEntity, kGlobal };

struct Address {
  AddressKind kind{AddressKind::kUnknown};
  std::string entity_type;           // "areas" | "components" | "apps" | "functions"
  std::string entity_id;             // kEntity only
  std::string family;                // kEntity: "" for the entity itself. kGlobal: first segment.
  std::string resource_id;           // normalized, "" when the address ends at the family
  bool docs{false};                  // the request is "<address>/docs"
  std::optional<UserRole> min_role;  // level of the matched route
  // Level of the GET route that reads this address; nullopt when none does.
  std::optional<UserRole> read_min_role;
  std::string server_route;  // kServer only: OpenAPI path of the matched route
};

/// A role list configuration the gateway cannot honour, or a route pattern that does not compile.
/// The message is one line: the parameter or the route, the entry when the rule is about one, and
/// the rule's phrase.
class PolicyConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// The entities one role may see, read from one cache state.
class EntitySet {
 public:
  /// True when the role's `GET` lists leave every entity visible.
  bool everything() const {
    return everything_;
  }
  bool contains(std::string_view type, std::string_view id) const;

  /// The entity exists in the cache state this set was read from.
  bool knows(std::string_view type, std::string_view id) const;

  /// Generation of the cache state this set was read from; nullopt when it moved during the read.
  std::optional<uint64_t> generation() const {
    return generation_;
  }

 private:
  friend class RolePolicy;
  std::optional<uint64_t> generation_;
  bool everything_{false};
  std::unordered_set<std::string> keys_;   // visible entities, "<type>/<id>"
  std::unordered_set<std::string> known_;  // every entity of the cache state
  std::vector<ThreadSafeEntityCache::TopologyNode> nodes_;
};

/// One view of the tree, shared by the decision and the filter of a request.
using VisibilityPtr = std::shared_ptr<const EntitySet>;

/// Per-role lists of `HTTP method -> addresses`, compiled once.
///
/// The built-in role table stays the ceiling: this object is asked only after
/// the table has allowed a request, and can only narrow it.
class RolePolicy {
 public:
  struct Environment {
    bool auth_enabled{false};                                  // the state in force
    AuthRequirement require_auth_for{AuthRequirement::WRITE};  // the level in force
    std::vector<std::string> public_routes;                    // auth.public_routes as configured
    std::string api_prefix;                                    // "/api/v1"
    bool runtime_only_discovery{false};                        // the discovery mode in force
    std::string hybrid_fallback_cause;                         // why hybrid fell back to runtime_only, or ""
  };

  /// Compiles the lists and applies the startup rules. Throws PolicyConfigError.
  RolePolicy(RoleLists lists, std::vector<RouteShape> routes, const Environment & env);

  bool is_default() const;             // no list narrowed and the flag off
  bool narrowed(UserRole role) const;  // any of the role's four lists is not the default
  bool hide_inaccessible() const;

  /// Finds the first route shape of `method` whose pattern matches `path` (with the API prefix).
  Address classify(std::string_view method, std::string_view path) const;

  /// Notices about entries that are valid but probably not what was meant.
  const std::vector<std::string> & warnings() const;

  /// The role's `GET` lists leave something out and the flag is on: its answers are filtered.
  bool filters(UserRole role) const;

  /// The flag is on and the role is not admin: its `/docs` describe only what it may use.
  bool filters_docs(UserRole role) const;

  /// "/api/v1": the prefix `classify` expects on a path.
  const std::string & api_prefix() const {
    return api_prefix_;
  }

  /// The route `method openapi_path` is one the role can call on at least one address, judged
  /// from the lists alone. A route the registry does not hold (a plugin route) is admin-only.
  bool may_ever_call(UserRole role, std::string_view method, std::string_view openapi_path) const;

  /// The role's level admits the address and `allows` accepts `method` on it.
  bool may_call(UserRole role, std::string_view method, const Address & address, const ThreadSafeEntityCache * tree,
                VisibilityPtr * shared = nullptr) const;

  /// `may_call` on the address, or on one resource of its family that an entry of the role names
  /// on the same entity. For an address whose resource ID stands for any resource of the family.
  bool may_call_some_resource(UserRole role, std::string_view method, const Address & address,
                              const ThreadSafeEntityCache * tree, VisibilityPtr * shared = nullptr) const;

  /// Entities with a `GET` entry of the role (own or inherited) on them in any form, below
  /// a whole-entity entry, or above such an entity. One cache state. Kept per role until the
  /// generation of `tree` moves; `tree` must outlive the policy.
  VisibilityPtr snapshot(UserRole role, const ThreadSafeEntityCache & tree) const;

  /// The `GET` address of one entity, family or resource.
  Address address_of(std::string_view type, std::string_view id, std::string_view family,
                     std::string_view resource) const;

  /// The role's level admits the address and `allows` accepts a `GET` of it.
  bool may_read(UserRole role, const Address & address, const ThreadSafeEntityCache * tree,
                VisibilityPtr * shared = nullptr) const;

  /// A `GET` entry of the role names one resource of this family on the entity.
  bool grants_resource_in(UserRole role, std::string_view type, std::string_view id, std::string_view family) const;

  /// The role's `GET` access to the resources of one collection of one entity. A default-constructed
  /// value reads everything.
  class Collection {
   public:
    Collection() = default;

    /// The role's lists leave something out of this collection.
    bool filtering() const;

    /// The role may `GET` the whole collection, so no element is hidden.
    bool holds_all() const;

    /// A `GET` of the resource is not refused.
    bool reads(std::string_view resource_id) const;

    /// A grant of this collection can name a resource owned by the member of an aggregated address.
    bool names_member(std::string_view member) const;

    /// An entry names the member in its own resource half (`member:resource`), or the role
    /// holds the whole collection. A wildcard entry makes a member asked but does not name it.
    bool names_member_explicitly(std::string_view member) const;

   private:
    friend class RolePolicy;
    struct State;
    std::shared_ptr<State> state_;
  };

  /// `tree` is the cache the entity lives in; it may be null.
  Collection collection_of(UserRole role, std::string_view type, std::string_view id, std::string_view family,
                           const ThreadSafeEntityCache * tree) const;

  /// `tree` supplies the entity parents for whole-entity entries; without it only the
  /// addressed entity itself is matched.
  /// `shared`, when given, holds the role's view of the tree: it is read when set and filled
  /// when the decision needs it, so a caller that decides and then filters reads the tree once.
  bool allows(UserRole role, std::string_view method, const Address & address, const ThreadSafeEntityCache * tree,
              VisibilityPtr * shared = nullptr) const;

 private:
  enum class EntryKind { kAll, kGlobal, kEntityFamily, kEntityWhole };

  struct Entry {
    EntryKind kind{EntryKind::kAll};
    std::string text;      // as configured
    std::string type;      // "**" | "*" | areas | components | apps | functions
    std::string id;        // id pattern, entity kinds
    std::string family;    // family or global name
    std::string resource;  // resource pattern, "" when none
    bool has_resource{false};
  };

  struct RoleList {
    bool is_default{true};  // no list given, or it contains "/**"
    std::vector<Entry> entries;
  };

  struct Shape {
    RouteShape route;
    std::regex pattern;
    std::vector<std::string> params;  // template parameter names, in capture order
    Address templ;                    // address of the template, ids left empty
    std::string entity_param;         // template parameter holding the entity ID
    std::string resource_param;       // template parameter holding the resource ID, or ""
    std::string resource_literal;     // literal resource segment when resource_param is ""
    bool resource_single{false};      // the router captures resource_param as one path segment
    bool has_resource{false};
    bool docs_subtree{false};
    bool two_entity{false};
  };

  struct Context;

  const RoleList & list_of(UserRole role, std::string_view method) const;
  Address classify_inner(std::string_view method, std::string_view path, int depth) const;
  bool covers(const Entry & entry, const Address & address, const Context & ctx) const;
  static bool group_is_single_segment(const Shape & shape, const std::vector<std::string> & groups);
  static bool covers_resource(const Entry & entry, const Address & address);
  static bool covers_entity_resource(const Entry & entry, const Address & address, const Context & ctx);
  static size_t member_split(const Address & address, const Context & ctx);
  static bool is_member(const Address & address, std::string_view member, const Context & ctx);
  static bool names_resource(const Entry & entry, const Shape & shape);
  static std::string reached_resource(const Entry & entry, const Shape & shape);
  bool covers_whole_entity(const Entry & entry, const Address & address, const Context & ctx) const;
  bool covers_any(const RoleList & list, const Address & address, const Context & ctx) const;
  bool admits(UserRole role, const Address & address) const;
  bool allowed_by_lists(UserRole role, std::string_view method, const Address & address, const Context & ctx) const;
  bool grants_cover(UserRole role, std::string_view method, const Address & address, const Context & ctx) const;
  bool can_reach(const Entry & entry, const Shape & shape) const;
  bool reaches_ever(const Entry & entry, const Shape & shape) const;
  std::set<std::string> visible_types(UserRole role) const;
  bool opened_on_the_way(UserRole role, const Shape & shape) const;
  bool member_named(UserRole role, const Address & base, std::string_view member, const Context & ctx,
                    bool explicit_only = false) const;
  void pick_resources(Collection::State & state) const;
  VisibilityPtr build_snapshot(UserRole role, const ThreadSafeEntityCache & tree) const;
  void assign_read_levels();
  bool on_the_way(UserRole role, const Address & address, const ThreadSafeEntityCache * tree,
                  VisibilityPtr * shared) const;

  Entry parse_entry(const std::string & param, const std::string & text) const;
  void check(const Environment & env);

  RoleLists lists_;
  std::string api_prefix_;
  std::vector<Shape> shapes_;
  std::map<UserRole, std::map<std::string, RoleList>> compiled_;
  std::vector<std::string> entity_families_;                    // registered, from the route shapes
  std::vector<std::string> global_families_;                    // registered, from the route shapes
  std::set<std::pair<std::string, std::string>> get_families_;  // (entity type, family) with a GET route
  std::vector<std::string> warnings_;
  bool has_docs_subtree_{false};
  bool any_narrowed_{false};
  mutable std::mutex snapshots_mutex_;
  mutable std::map<UserRole, std::pair<const ThreadSafeEntityCache *, VisibilityPtr>> snapshots_;
};

}  // namespace auth
}  // namespace ros2_medkit_gateway
