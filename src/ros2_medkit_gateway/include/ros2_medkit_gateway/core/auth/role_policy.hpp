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

#include <map>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "ros2_medkit_gateway/core/auth/auth_config.hpp"

namespace ros2_medkit_gateway {

class ThreadSafeEntityCache;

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

/// A role list configuration the gateway cannot honour. The message is one line
/// and names the parameter, the entry and the rule.
class PolicyConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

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

  /// `tree` supplies the entity parents for whole-entity entries; without it only the
  /// addressed entity itself is matched.
  bool allows(UserRole role, std::string_view method, const Address & address,
              const ThreadSafeEntityCache * tree) const;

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
  static bool names_resource(const Entry & entry, const Shape & shape);
  static std::string reached_resource(const Entry & entry, const Shape & shape);
  bool covers_whole_entity(const Entry & entry, const Address & address, const Context & ctx) const;
  bool covers_any(const RoleList & list, const Address & address, const Context & ctx) const;
  bool admits(UserRole role, const Address & address) const;
  bool allowed_by_lists(UserRole role, std::string_view method, const Address & address, const Context & ctx) const;
  bool grants_cover(UserRole role, std::string_view method, const Address & address, const Context & ctx) const;
  bool can_reach(const Entry & entry, const Shape & shape) const;
  void assign_read_levels();

  Entry parse_entry(const std::string & param, const std::string & text) const;
  void check(const Environment & env);

  RoleLists lists_;
  std::string api_prefix_;
  std::vector<Shape> shapes_;
  std::map<UserRole, std::map<std::string, RoleList>> compiled_;
  std::vector<std::string> entity_families_;  // registered, from the route shapes
  std::vector<std::string> global_families_;  // registered, from the route shapes
  std::vector<std::string> warnings_;
  bool has_docs_subtree_{false};
  bool any_narrowed_{false};
};

}  // namespace auth
}  // namespace ros2_medkit_gateway
