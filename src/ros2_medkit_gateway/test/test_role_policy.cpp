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

// Grammar, matching and rule tables of the role policy. Regression checks on
// pure logic; whether the gateway enforces them is proven by the integration
// tests.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/auth/role_policy.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"

using ros2_medkit_gateway::App;
using ros2_medkit_gateway::Area;
using ros2_medkit_gateway::AuthRequirement;
using ros2_medkit_gateway::Component;
using ros2_medkit_gateway::Function;
using ros2_medkit_gateway::ThreadSafeEntityCache;
using ros2_medkit_gateway::UserRole;
using ros2_medkit_gateway::auth::Address;
using ros2_medkit_gateway::auth::AddressKind;
using ros2_medkit_gateway::auth::PolicyConfigError;
using ros2_medkit_gateway::auth::RoleLists;
using ros2_medkit_gateway::auth::RolePolicy;
using ros2_medkit_gateway::auth::RouteShape;

namespace {

constexpr const char * kPrefix = "/api/v1";

// The same conversion the route registry applies: a trailing data or
// configuration id and every operation id take the rest of the path.
std::string to_regex(const std::string & openapi_path) {
  if (openapi_path == "/") {
    return "/?$";
  }
  std::string out;
  for (size_t i = 0; i < openapi_path.size();) {
    if (openapi_path[i] != '{') {
      out += openapi_path[i++];
      continue;
    }
    const size_t close = openapi_path.find('}', i);
    const std::string name = openapi_path.substr(i + 1, close - i - 1);
    const bool last = close + 1 >= openapi_path.size();
    out += (name == "operation_id" || (last && (name == "data_id" || name == "config_id"))) ? "(.+)" : "([^/]+)";
    i = close + 1;
  }
  return out + "/?$";
}

RouteShape shape(const std::string & method, const std::string & path, std::optional<UserRole> role) {
  return RouteShape{method, path, to_regex(path), role};
}

std::vector<RouteShape> routes(bool operator_level_get = false) {
  const auto V = UserRole::VIEWER;
  const auto O = UserRole::OPERATOR;
  const auto C = UserRole::CONFIGURATOR;
  std::vector<RouteShape> r;
  r.push_back(shape("GET", "/docs", V));
  r.push_back(RouteShape{"GET", "/{entity_path}/docs", "(.+)/docs$", V});
  r.push_back(shape("GET", "/health", V));
  r.push_back(shape("GET", "/version-info", V));
  r.push_back(shape("GET", "/", V));
  r.push_back(shape("POST", "/auth/token", std::nullopt));
  for (const char * type : {"areas", "components", "apps", "functions"}) {
    const std::string list = std::string("/") + type;
    const std::string one = list + "/{" + std::string(type).substr(0, std::string(type).size() - 1) + "_id}";
    r.push_back(shape("GET", list, V));
    r.push_back(shape("GET", one, V));
    r.push_back(shape("GET", one + "/data", V));
    r.push_back(shape("GET", one + "/data/{data_id}", V));
    r.push_back(shape("PUT", one + "/data/{data_id}", O));
    r.push_back(shape("GET", one + "/operations", V));
    r.push_back(shape("GET", one + "/operations/{operation_id}", V));
    r.push_back(shape("POST", one + "/operations/{operation_id}/executions", O));
    r.push_back(shape("GET", one + "/configurations", V));
    r.push_back(shape("GET", one + "/configurations/{config_id}", V));
    r.push_back(shape("PUT", one + "/configurations/{config_id}", C));
    r.push_back(shape("DELETE", one + "/configurations", C));
    r.push_back(shape("GET", one + "/faults", V));
    r.push_back(shape("GET", one + "/faults/{fault_code}", V));
    r.push_back(shape("DELETE", one + "/faults/{fault_code}", O));
    r.push_back(shape("GET", one + "/logs", V));
    r.push_back(shape("GET", one + "/logs/configuration", V));
    r.push_back(shape("PUT", one + "/logs/configuration", C));
    r.push_back(shape("GET", one + "/status", V));
    r.push_back(shape("PUT", one + "/status/{action}", O));
    r.push_back(shape("GET", one + "/bulk-data", V));
    r.push_back(shape("GET", one + "/bulk-data/{category_id}", V));
    r.push_back(shape("GET", one + "/subareas", V));
  }
  r.push_back(shape("GET", "/areas/{area_id}/subareas/{subarea_id}/bulk-data", V));
  r.push_back(shape("GET", "/faults", V));
  r.push_back(shape("GET", "/faults/stream", V));
  r.push_back(shape("DELETE", "/faults", O));
  if (operator_level_get) {
    r.push_back(shape("GET", "/apps/{app_id}/status/{action}", O));
  }
  r.push_back(shape("GET", "/updates", V));
  r.push_back(shape("GET", "/updates/{update_id}", V));
  r.push_back(shape("PUT", "/updates/{update_id}/prepare", C));
  return r;
}

RolePolicy::Environment closed_env() {
  RolePolicy::Environment env;
  env.auth_enabled = true;
  env.require_auth_for = AuthRequirement::ALL;
  env.api_prefix = kPrefix;
  return env;
}

using Lists = std::vector<std::pair<std::pair<UserRole, std::string>, std::vector<std::string>>>;

RoleLists make(const Lists & lists) {
  RoleLists out;
  for (const auto & item : lists) {
    out.entries[item.first.first][item.first.second] = item.second;
  }
  return out;
}

RolePolicy build(const Lists & lists, const RolePolicy::Environment & env = closed_env()) {
  return RolePolicy(make(lists), routes(), env);
}

std::string refusal(const Lists & lists, const RolePolicy::Environment & env = closed_env()) {
  try {
    build(lists, env);
  } catch (const PolicyConfigError & e) {
    return e.what();
  }
  return std::string();
}

bool allowed(const RolePolicy & policy, UserRole role, const std::string & method, const std::string & path) {
  return policy.allows(role, method, policy.classify(method, std::string(kPrefix) + path), nullptr);
}

const std::vector<std::string> kClosed = {""};

}  // namespace

TEST(RolePolicyClassify, ReadsAddressFromTheMatchedRoute) {
  const auto policy = build({});
  struct Case {
    std::string method, path;
    AddressKind kind;
    std::string type, id, family, resource;
    bool docs;
  };
  const std::vector<Case> cases = {
      {"GET", "/health", AddressKind::kServer, "", "", "", "", false},
      {"GET", "/health/", AddressKind::kServer, "", "", "", "", false},
      {"GET", "/", AddressKind::kServer, "", "", "", "", false},
      {"POST", "/auth/token", AddressKind::kServer, "", "", "", "", false},
      {"GET", "/apps", AddressKind::kEntityList, "apps", "", "", "", false},
      {"GET", "/apps/x", AddressKind::kEntity, "apps", "x", "", "", false},
      {"GET", "/apps/x/faults", AddressKind::kEntity, "apps", "x", "faults", "", false},
      {"GET", "/apps/x/faults/F1", AddressKind::kEntity, "apps", "x", "faults", "F1", false},
      {"GET", "/apps/x/data/a/b/c", AddressKind::kEntity, "apps", "x", "data", "a/b/c", false},
      {"GET", "/apps/x/data//a/b/", AddressKind::kEntity, "apps", "x", "data", "a/b", false},
      {"GET", "/apps/x/logs/configuration", AddressKind::kEntity, "apps", "x", "logs", "configuration", false},
      {"PUT", "/apps/x/status/start", AddressKind::kEntity, "apps", "x", "status", "start", false},
      {"POST", "/apps/x/operations/y/executions", AddressKind::kEntity, "apps", "x", "operations", "y", false},
      {"POST", "/apps/x/operations/p/q/executions", AddressKind::kEntity, "apps", "x", "operations", "p/q", false},
      {"GET", "/faults", AddressKind::kGlobal, "", "", "faults", "", false},
      {"GET", "/faults/stream", AddressKind::kGlobal, "", "", "faults", "stream", false},
      {"GET", "/apps/x/docs", AddressKind::kEntity, "apps", "x", "", "", true},
      {"GET", "/apps/x/data/a/b/docs", AddressKind::kEntity, "apps", "x", "data", "a/b", true},
      {"GET", "/faults/docs", AddressKind::kGlobal, "", "", "faults", "", true},
      {"GET", "/health/docs", AddressKind::kServer, "", "", "", "", true},
      {"GET", "/apps/docs", AddressKind::kEntityList, "apps", "", "", "", true},
      {"GET", "/nothing", AddressKind::kUnknown, "", "", "", "", false},
      {"GET", "/apps/x/docs/docs", AddressKind::kUnknown, "", "", "", "", true},
      {"HEAD", "/apps", AddressKind::kUnknown, "", "", "", "", false},
      {"GET", "/areas/a/subareas/s/bulk-data", AddressKind::kUnknown, "", "", "", "", false},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(c.method + " " + c.path);
    const Address a = policy.classify(c.method, std::string(kPrefix) + c.path);
    EXPECT_EQ(a.kind, c.kind);
    EXPECT_EQ(a.entity_type, c.type);
    EXPECT_EQ(a.entity_id, c.id);
    EXPECT_EQ(a.family, c.family);
    EXPECT_EQ(a.resource_id, c.resource);
    EXPECT_EQ(a.docs, c.docs);
  }
  EXPECT_EQ(policy.classify("GET", "/apps").kind, AddressKind::kUnknown);  // no API prefix
}

TEST(RolePolicyDefaults, NoListsIsDefaultAndAllowsEverything) {
  const auto policy = build({});
  EXPECT_TRUE(policy.is_default());
  EXPECT_FALSE(policy.narrowed(UserRole::VIEWER));
  EXPECT_TRUE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/data/y"));
  EXPECT_TRUE(allowed(policy, UserRole::OPERATOR, "POST", "/apps/x/operations/y/executions"));
}

TEST(RolePolicyDefaults, EveryListSetToTheDefaultIsTheDefault) {
  Lists lists;
  for (const auto role : {UserRole::VIEWER, UserRole::OPERATOR, UserRole::CONFIGURATOR}) {
    for (const char * method : {"GET", "POST", "PUT", "DELETE"}) {
      lists.push_back({{role, method}, {"/**"}});
    }
  }
  const auto policy = build(lists);
  EXPECT_TRUE(policy.is_default());
  EXPECT_FALSE(policy.narrowed(UserRole::CONFIGURATOR));
}

TEST(RolePolicyDecision, ViewerGetNarrowedToGlobalFaults) {
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/faults"}}});
  EXPECT_TRUE(policy.narrowed(UserRole::VIEWER));
  EXPECT_FALSE(policy.narrowed(UserRole::OPERATOR));
  struct Case {
    UserRole role;
    std::string method, path;
    bool expect;
  };
  const std::vector<Case> cases = {
      {UserRole::VIEWER, "GET", "/faults", true},
      {UserRole::VIEWER, "GET", "/faults/", true},
      {UserRole::VIEWER, "GET", "/faults/stream", true},
      {UserRole::VIEWER, "GET", "/apps", false},
      {UserRole::VIEWER, "GET", "/apps/x/faults", false},
      {UserRole::VIEWER, "GET", "/updates", false},
      {UserRole::VIEWER, "GET", "/nothing", false},
      {UserRole::VIEWER, "GET", "/faults/docs", true},
      {UserRole::VIEWER, "GET", "/apps/x/docs", false},
      {UserRole::VIEWER, "GET", "/health", true},
      {UserRole::VIEWER, "GET", "/docs", true},
      {UserRole::VIEWER, "GET", "/", true},
      {UserRole::VIEWER, "POST", "/auth/token", true},
      {UserRole::VIEWER, "HEAD", "/apps", true},
      {UserRole::VIEWER, "PATCH", "/apps", true},
      {UserRole::OPERATOR, "GET", "/apps/x/data/y", true},
      {UserRole::CONFIGURATOR, "PUT", "/apps/x/configurations/p", true},
      {UserRole::ADMIN, "GET", "/apps", true},
      {UserRole::ADMIN, "DELETE", "/faults", true},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(c.method + " " + c.path);
    EXPECT_EQ(allowed(policy, c.role, c.method, c.path), c.expect);
  }
}

TEST(RolePolicyDecision, FamilyEntriesHaveOneMeaningInBothSpellings) {
  for (const char * spelling : {"/**/data", "/*/*/data"}) {
    SCOPED_TRACE(spelling);
    const auto policy = build({{{UserRole::VIEWER, "GET"}, {spelling}}});
    EXPECT_TRUE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/data"));
    EXPECT_TRUE(allowed(policy, UserRole::VIEWER, "GET", "/areas/a/data/some/topic"));
    EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x"));
    EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps"));
    EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/data-categories"));
    EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/faults"));
    EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/faults"));
  }
}

TEST(RolePolicyDecision, DocsEntryCoversDocsUnderAnyEntity) {
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/**/docs"}}});
  EXPECT_TRUE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/docs"));
  EXPECT_TRUE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/data/y/docs"));
  EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x"));
  EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps/docs"));
}

TEST(RolePolicyDecision, StrongerRoleInheritsAndWeakerGainsNothing) {
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/faults"}},
                             {{UserRole::OPERATOR, "GET"}, {"/**/data"}},
                             {{UserRole::OPERATOR, "POST"}, kClosed},
                             {{UserRole::OPERATOR, "PUT"}, kClosed},
                             {{UserRole::OPERATOR, "DELETE"}, kClosed}});
  EXPECT_TRUE(allowed(policy, UserRole::OPERATOR, "GET", "/faults"));
  EXPECT_TRUE(allowed(policy, UserRole::OPERATOR, "GET", "/apps/x/data"));
  EXPECT_FALSE(allowed(policy, UserRole::OPERATOR, "GET", "/apps/x/faults"));
  EXPECT_FALSE(allowed(policy, UserRole::VIEWER, "GET", "/apps/x/data"));
  // configurator is at its defaults and keeps everything its level allows
  EXPECT_TRUE(allowed(policy, UserRole::CONFIGURATOR, "GET", "/apps/x/faults"));
  EXPECT_TRUE(allowed(policy, UserRole::CONFIGURATOR, "POST", "/apps/x/operations/y/executions"));
  // operator's own writes are closed
  EXPECT_FALSE(allowed(policy, UserRole::OPERATOR, "POST", "/apps/x/operations/y/executions"));
  EXPECT_FALSE(allowed(policy, UserRole::OPERATOR, "PUT", "/apps/x/data/y"));
}

TEST(RolePolicyDecision, WeakerRoleWithoutRoutesOfAMethodGivesNothing) {
  // viewer has no POST route, so its default POST list grants operator nothing.
  const auto policy = build({{{UserRole::OPERATOR, "POST"}, kClosed},
                             {{UserRole::OPERATOR, "PUT"}, kClosed},
                             {{UserRole::OPERATOR, "DELETE"}, kClosed}});
  EXPECT_FALSE(allowed(policy, UserRole::OPERATOR, "POST", "/apps/x/operations/y/executions"));
  EXPECT_TRUE(allowed(policy, UserRole::OPERATOR, "GET", "/apps/x/operations"));
}

TEST(RolePolicyDecision, EntryOrderAndDuplicatesDoNotChangeDecisions) {
  const std::vector<std::string> forward = {"/**/data", "/**/faults", "/faults", "/**/logs"};
  const std::vector<std::string> reversed = {"/**/logs", "/faults", "/**/faults", "/**/data"};
  std::vector<std::string> many;
  for (int i = 0; i < 10; ++i) {
    many.insert(many.end(), forward.begin(), forward.end());
  }
  many.push_back("/**/status");
  many.push_back("/**/status");
  std::vector<std::string> distinct = forward;
  distinct.push_back("/**/status");
  const auto a = build({{{UserRole::VIEWER, "GET"}, forward}});
  const auto b = build({{{UserRole::VIEWER, "GET"}, reversed}});
  const auto c = build({{{UserRole::VIEWER, "GET"}, many}});
  const auto d = build({{{UserRole::VIEWER, "GET"}, distinct}});
  for (const char * path : {"/apps/x/data", "/apps/x/faults", "/faults", "/apps/x/logs", "/apps/x/status", "/apps",
                            "/apps/x", "/updates", "/apps/x/operations"}) {
    SCOPED_TRACE(path);
    EXPECT_EQ(allowed(a, UserRole::VIEWER, "GET", path), allowed(b, UserRole::VIEWER, "GET", path));
    EXPECT_EQ(allowed(c, UserRole::VIEWER, "GET", path), allowed(d, UserRole::VIEWER, "GET", path));
  }
  EXPECT_TRUE(allowed(c, UserRole::VIEWER, "GET", "/apps/x/status"));
  EXPECT_FALSE(allowed(a, UserRole::VIEWER, "GET", "/apps/x/status"));
}

TEST(RolePolicyDecision, EmptyListClosesTheMethodForOwnEntries) {
  const auto closed = build({{{UserRole::VIEWER, "GET"}, kClosed}});
  EXPECT_FALSE(allowed(closed, UserRole::VIEWER, "GET", "/apps"));
  EXPECT_FALSE(allowed(closed, UserRole::VIEWER, "GET", "/faults"));
  EXPECT_TRUE(allowed(closed, UserRole::VIEWER, "GET", "/health"));
  const auto restored = build({});
  EXPECT_TRUE(allowed(restored, UserRole::VIEWER, "GET", "/apps"));
}

TEST(RolePolicyDecision, ListContainingEverythingIsTheDefault) {
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/faults", "/**"}}});
  EXPECT_FALSE(policy.narrowed(UserRole::VIEWER));
  EXPECT_TRUE(allowed(policy, UserRole::VIEWER, "GET", "/apps"));
}

TEST(RolePolicyStartup, EveryRefusalNamesItsRule) {
  struct Case {
    std::string name;
    Lists lists;
    std::string phrase;
  };
  const Lists narrowed_viewer = {{{UserRole::VIEWER, "GET"}, {"/faults"}}};
  const std::vector<Case> cases = {
      {"unknown entity type", {{{UserRole::VIEWER, "GET"}, {"/robots/x/data"}}}, "entry does not parse"},
      {"unknown family", {{{UserRole::VIEWER, "GET"}, {"/**/telemetry"}}}, "entry does not parse"},
      {"unknown global", {{{UserRole::VIEWER, "GET"}, {"/telemetry"}}}, "entry does not parse"},
      {"server route", {{{UserRole::VIEWER, "GET"}, {"/health"}}}, "entry does not parse"},
      {"docs main", {{{UserRole::VIEWER, "GET"}, {"/docs"}}}, "entry does not parse"},
      {"slash alone", {{{UserRole::VIEWER, "GET"}, {"/"}}}, "entry does not parse"},
      {"entity list", {{{UserRole::VIEWER, "GET"}, {"/apps"}}}, "entry does not parse"},
      {"empty segment", {{{UserRole::VIEWER, "GET"}, {"/**//data"}}}, "entry does not parse"},
      {"trailing slash", {{{UserRole::VIEWER, "GET"}, {"/faults/"}}}, "entry does not parse"},
      {"api prefix", {{{UserRole::VIEWER, "GET"}, {"/api/v1/faults"}}}, "entry does not parse"},
      {"no leading slash", {{{UserRole::VIEWER, "GET"}, {"faults"}}}, "entry does not parse"},
      {"double star alone as family", {{{UserRole::VIEWER, "GET"}, {"/**/**"}}}, "entry does not parse"},
      {"viewer POST above ceiling",
       {{{UserRole::VIEWER, "POST"}, {"/**/operations"}}},
       "entry is above the role's level"},
      {"viewer PUT above ceiling", {{{UserRole::VIEWER, "PUT"}, {"/**/data"}}}, "entry is above the role's level"},
      {"viewer DELETE above ceiling", {{{UserRole::VIEWER, "DELETE"}, {"/faults"}}}, "entry is above the role's level"},
      {"operator PUT on configurations",
       {{{UserRole::OPERATOR, "PUT"}, {"/**/configurations"}}},
       "entry is above the role's level"},
      {"default write list wider than narrowed GET",
       {{{UserRole::OPERATOR, "GET"}, {"/**/data"}}, {{UserRole::VIEWER, "GET"}, {"/faults"}}},
       "write is wider than read"},
      {"explicit write list wider than narrowed GET",
       {{{UserRole::OPERATOR, "GET"}, {"/**/data"}},
        {{UserRole::VIEWER, "GET"}, {"/faults"}},
        {{UserRole::OPERATOR, "POST"}, {"/**/operations"}},
        {{UserRole::OPERATOR, "PUT"}, kClosed},
        {{UserRole::OPERATOR, "DELETE"}, kClosed}},
       "write is wider than read"},
      {"operator GET with nothing to narrow", {{{UserRole::OPERATOR, "GET"}, {"/**/data"}}}, "list has no effect"},
      {"non-landed family", {{{UserRole::VIEWER, "GET"}, {"/**/bulk-data"}}}, "entry form not supported yet"},
      {"non-landed global", {{{UserRole::VIEWER, "GET"}, {"/updates"}}}, "entry form not supported yet"},
      {"entity resource of a non-landed family",
       {{{UserRole::VIEWER, "GET"}, {"/apps/x/bulk-data/rosbags"}}},
       "entry form not supported yet"},
      {"entity non-landed family",
       {{{UserRole::VIEWER, "GET"}, {"/apps/x/bulk-data"}}},
       "entry form not supported yet"},
      {"entity id with a bad character", {{{UserRole::VIEWER, "GET"}, {"/apps/x%20y"}}}, "entry does not parse"},
      {"entity entry above the ceiling",
       {{{UserRole::VIEWER, "POST"}, {"/apps/x"}}},
       "entry is above the role's level"},
      {"narrowed write list wider than the read",
       {{{UserRole::VIEWER, "GET"}, {"/faults"}},
        {{UserRole::OPERATOR, "GET"}, {"/apps/x/operations"}},
        {{UserRole::OPERATOR, "POST"}, {"/apps/y/operations"}},
        {{UserRole::OPERATOR, "PUT"}, kClosed},
        {{UserRole::OPERATOR, "DELETE"}, kClosed}},
       "write is wider than read"},
      {"whole component write wider than a family read",
       {{{UserRole::VIEWER, "GET"}, {"/faults"}},
        {{UserRole::OPERATOR, "GET"}, {"/components/c/operations"}},
        {{UserRole::OPERATOR, "POST"}, {"/components/c"}},
        {{UserRole::OPERATOR, "PUT"}, kClosed},
        {{UserRole::OPERATOR, "DELETE"}, kClosed}},
       "write is wider than read"},
      {"default write list wider than an area read",
       {{{UserRole::VIEWER, "GET"}, {"/faults"}},
        {{UserRole::OPERATOR, "GET"}, {"/areas/a1"}},
        {{UserRole::OPERATOR, "POST"}, kClosed},
        {{UserRole::OPERATOR, "DELETE"}, kClosed}},
       "write is wider than read"},
      {"resource of a non-landed global",
       {{{UserRole::VIEWER, "GET"}, {"/updates/u1"}}},
       "entry form not supported yet"},
      {"flag", {}, "hide_inaccessible is not available yet"},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(c.name);
    auto env = closed_env();
    RoleLists lists = make(c.lists);
    lists.hide_inaccessible = c.name == "flag";
    try {
      RolePolicy policy(lists, routes(), env);
      ADD_FAILURE() << "started";
    } catch (const PolicyConfigError & e) {
      EXPECT_NE(std::string(e.what()).find(c.phrase), std::string::npos) << e.what();
      EXPECT_EQ(std::string(e.what()).find('\n'), std::string::npos);
    }
  }

  // Rule 1: the auth state in force.
  auto off = closed_env();
  off.auth_enabled = false;
  EXPECT_NE(refusal(narrowed_viewer, off).find("role lists need authentication on every request"), std::string::npos);
  auto write = closed_env();
  write.require_auth_for = AuthRequirement::WRITE;
  EXPECT_NE(refusal(narrowed_viewer, write).find("role lists need authentication on every request"), std::string::npos);
  auto none = closed_env();
  none.require_auth_for = AuthRequirement::NONE;
  EXPECT_NE(refusal(narrowed_viewer, none).find("role lists need authentication on every request"), std::string::npos);
  EXPECT_EQ(refusal({}, off), "");  // no lists: any auth state starts

  // Rule 10.
  auto pub = closed_env();
  pub.public_routes = {"GET /api/v1/apps"};
  EXPECT_NE(refusal(narrowed_viewer, pub).find("public route bypasses the role lists"), std::string::npos);
  pub.public_routes = {"GET /api/v1/docs"};
  EXPECT_NE(refusal(narrowed_viewer, pub).find("public route bypasses the role lists"), std::string::npos);
  pub.public_routes = {"POST /api/v1/health"};
  EXPECT_NE(refusal(narrowed_viewer, pub).find("public route bypasses the role lists"), std::string::npos);
  for (const char * ok :
       {"GET /api/v1/health", "GET /api/v1/health/", "GET /api/v1/version-info", "GET /api/v1/", ""}) {
    pub.public_routes = {ok};
    EXPECT_EQ(refusal(narrowed_viewer, pub), "") << ok;
  }
  pub.public_routes = {"GET /api/v1/apps"};
  EXPECT_EQ(refusal({}, pub), "");  // no lists: any public route is the base's business
}

TEST(RolePolicyStartup, ConfigurationsThatMustStart) {
  EXPECT_EQ(refusal({}), "");
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "GET"}, {"/faults"}}}), "");
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "GET"}, kClosed}}), "");
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "POST"}, kClosed}, {{UserRole::VIEWER, "PUT"}, kClosed}}), "");
  // operator.GET empty with viewer.GET narrowed: operator reads what viewer reads
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "GET"}, {"/faults"}},
                     {{UserRole::OPERATOR, "GET"}, kClosed},
                     {{UserRole::OPERATOR, "POST"}, kClosed},
                     {{UserRole::OPERATOR, "PUT"}, kClosed},
                     {{UserRole::OPERATOR, "DELETE"}, kClosed}}),
            "");
  // a write list covered by the GET list
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "GET"}, {"/faults"}},
                     {{UserRole::OPERATOR, "GET"}, {"/**/operations"}},
                     {{UserRole::OPERATOR, "POST"}, {"/**/operations"}},
                     {{UserRole::OPERATOR, "PUT"}, kClosed},
                     {{UserRole::OPERATOR, "DELETE"}, kClosed}}),
            "");
  // every list closed
  Lists all_closed;
  for (const auto role : {UserRole::VIEWER, UserRole::OPERATOR, UserRole::CONFIGURATOR}) {
    for (const char * method : {"GET", "POST", "PUT", "DELETE"}) {
      all_closed.push_back({{role, method}, kClosed});
    }
  }
  EXPECT_EQ(refusal(all_closed), "");
  const auto closed = build(all_closed);
  EXPECT_FALSE(allowed(closed, UserRole::CONFIGURATOR, "GET", "/apps"));
  EXPECT_TRUE(allowed(closed, UserRole::CONFIGURATOR, "GET", "/health"));
}

TEST(RolePolicyStartup, RefusalNamesParameterAndEntry) {
  const auto message = refusal({{{UserRole::OPERATOR, "GET"}, {"/**/telemetry"}}});
  EXPECT_NE(message.find("auth.roles.operator.GET"), std::string::npos) << message;
  EXPECT_NE(message.find("/**/telemetry"), std::string::npos) << message;
}

TEST(RolePolicyStartup, WriteReadCoverIgnoresAWeakerRoleThatCannotReachTheRoute) {
  // GET /apps/{id}/status/{action} is operator-level. viewer's "/**/status" names its
  // family but viewer cannot read that address, so it grants operator's PUT nothing.
  const Lists lists = {{{UserRole::VIEWER, "GET"}, {"/**/status"}},
                       {{UserRole::OPERATOR, "GET"}, {"/**/data"}},
                       {{UserRole::OPERATOR, "POST"}, kClosed},
                       {{UserRole::OPERATOR, "PUT"}, {"/**/status"}},
                       {{UserRole::OPERATOR, "DELETE"}, kClosed}};
  for (const bool operator_level_get : {false, true}) {
    SCOPED_TRACE(operator_level_get);
    std::string message;
    try {
      RolePolicy policy(make(lists), routes(operator_level_get), closed_env());
    } catch (const PolicyConfigError & e) {
      message = e.what();
    }
    if (operator_level_get) {
      EXPECT_NE(message.find("write is wider than read"), std::string::npos) << message;
    } else {
      EXPECT_EQ(message, "");
    }
  }
}

namespace {

Area area(const std::string & id, const std::string & parent = "") {
  Area a;
  a.id = id;
  a.parent_area_id = parent;
  return a;
}

Component component(const std::string & id, const std::string & area_id = "", const std::string & parent = "") {
  Component c;
  c.id = id;
  c.area = area_id;
  c.parent_component_id = parent;
  return c;
}

App app(const std::string & id, const std::string & component_id) {
  App a;
  a.id = id;
  a.component_id = component_id;
  return a;
}

Function function(const std::string & id, std::vector<std::string> hosts) {
  Function f;
  f.id = id;
  f.hosts = std::move(hosts);
  return f;
}

// area a1 > a1sub > c_top > c_child > app_deep; c_both sits in another area and under c_top.
// Cycles: acyc1/acyc2, aself, ccyc1/ccyc2. Parents that do not exist: ghost, ghost2.
std::unique_ptr<ThreadSafeEntityCache> tree() {
  auto cache = std::make_unique<ThreadSafeEntityCache>();
  cache->update_all({area("a1"), area("a1sub", "a1"), area("a_other"), area("acyc1", "acyc2"), area("acyc2", "acyc1"),
                     area("aself", "aself")},
                    {component("c_top", "a1sub"), component("c_child", "", "c_top"),
                     component("c_both", "a_other", "c_top"), component("ccyc1", "", "ccyc2"),
                     component("ccyc2", "", "ccyc1"), component("c_orphan", "ghost", "ghost2")},
                    {app("app_deep", "c_child"), app("app_orphan", "ghost"), app("app_cyc", "ccyc1"),
                     app("app_other", "c_both"), app("app_loose", "")},
                    {function("f1", {"app_deep"})});
  return cache;
}

bool covered(const RolePolicy & policy, const ThreadSafeEntityCache * cache, UserRole role, const std::string & path) {
  return policy.allows(role, "GET", policy.classify("GET", std::string(kPrefix) + path), cache);
}

}  // namespace

TEST(RolePolicyTree, WholeEntityEntryCoversWhatIsBelowIt) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/areas/a1"}}});
  struct Case {
    std::string path;
    bool expect;
  };
  const std::vector<Case> cases = {
      {"/areas/a1", true},
      {"/areas/a1/data", true},
      {"/areas/a1/subareas", true},
      {"/areas/a1/bulk-data", false},
      {"/areas/a1sub", true},
      {"/components/c_top/operations", true},
      {"/components/c_child", true},
      {"/components/c_both/faults", true},
      {"/apps/app_deep/data/some/topic", true},
      {"/apps/app_other/configurations", true},
      {"/areas/a_other", false},
      {"/apps/app_orphan", false},
      {"/apps/app_loose", false},
      {"/functions/f1", false},
      {"/areas", false},
      {"/faults", false},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(c.path);
    EXPECT_EQ(covered(policy, &cache, UserRole::VIEWER, c.path), c.expect);
  }
  // Without a tree only the addressed entity itself is matched.
  EXPECT_TRUE(covered(policy, nullptr, UserRole::VIEWER, "/areas/a1/data"));
  EXPECT_FALSE(covered(policy, nullptr, UserRole::VIEWER, "/apps/app_deep"));
}

TEST(RolePolicyTree, FamilyEntryCoversThatFamilyOfThatEntityOnly) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/areas/a1/faults"}}});
  EXPECT_TRUE(covered(policy, &cache, UserRole::VIEWER, "/areas/a1/faults"));
  EXPECT_TRUE(covered(policy, &cache, UserRole::VIEWER, "/areas/a1/faults/F1"));
  EXPECT_FALSE(covered(policy, &cache, UserRole::VIEWER, "/areas/a1"));
  EXPECT_FALSE(covered(policy, &cache, UserRole::VIEWER, "/areas/a1sub/faults"));
  EXPECT_FALSE(covered(policy, &cache, UserRole::VIEWER, "/apps/app_deep/faults"));
  EXPECT_FALSE(covered(policy, &cache, UserRole::VIEWER, "/areas/a1/data"));
}

TEST(RolePolicyTree, ComponentHasTwoParentEdges) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const auto by_area = build({{{UserRole::VIEWER, "GET"}, {"/areas/a_other"}}});
  const auto by_parent = build({{{UserRole::VIEWER, "GET"}, {"/components/c_top"}}});
  EXPECT_TRUE(covered(by_area, &cache, UserRole::VIEWER, "/apps/app_other/data"));
  EXPECT_FALSE(covered(by_area, &cache, UserRole::VIEWER, "/apps/app_deep/data"));
  EXPECT_TRUE(covered(by_parent, &cache, UserRole::VIEWER, "/apps/app_other/data"));
  EXPECT_TRUE(covered(by_parent, &cache, UserRole::VIEWER, "/apps/app_deep/data"));
  EXPECT_FALSE(covered(by_parent, &cache, UserRole::VIEWER, "/areas/a1sub"));
}

TEST(RolePolicyTree, FunctionDoesNotCoverItsApps) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const auto policy = build({{{UserRole::VIEWER, "GET"}, {"/functions/f1"}}});
  EXPECT_TRUE(covered(policy, &cache, UserRole::VIEWER, "/functions/f1/data"));
  EXPECT_FALSE(covered(policy, &cache, UserRole::VIEWER, "/apps/app_deep/data"));
}

TEST(RolePolicyTree, CyclesAndMissingParentsEndTheWalk) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const auto elsewhere = build({{{UserRole::VIEWER, "GET"}, {"/areas/a_other"}}});
  for (const char * path : {"/areas/acyc1/data", "/areas/aself/data", "/components/ccyc1/data", "/apps/app_cyc/data"}) {
    SCOPED_TRACE(path);
    EXPECT_FALSE(covered(elsewhere, &cache, UserRole::VIEWER, path));
  }
  // The walk reaches the far side of a cycle.
  const auto far = build({{{UserRole::VIEWER, "GET"}, {"/components/ccyc2"}}});
  EXPECT_TRUE(covered(far, &cache, UserRole::VIEWER, "/apps/app_cyc/data"));
  const auto self = build({{{UserRole::VIEWER, "GET"}, {"/areas/aself"}}});
  EXPECT_TRUE(covered(self, &cache, UserRole::VIEWER, "/areas/aself/data"));
  // A parent that is named but absent from the cache grants nothing.
  const auto ghost = build({{{UserRole::VIEWER, "GET"}, {"/components/ghost", "/areas/ghost", "/areas/ghost2"}}});
  EXPECT_FALSE(covered(ghost, &cache, UserRole::VIEWER, "/apps/app_orphan/data"));
  EXPECT_FALSE(covered(ghost, &cache, UserRole::VIEWER, "/components/c_orphan/data"));
}

TEST(RolePolicyTree, IdPatternsAndEntityLists) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const auto prefix = build({{{UserRole::VIEWER, "GET"}, {"/apps/app_d*"}}});
  EXPECT_TRUE(covered(prefix, &cache, UserRole::VIEWER, "/apps/app_deep"));
  EXPECT_FALSE(covered(prefix, &cache, UserRole::VIEWER, "/apps/app_other"));
  EXPECT_FALSE(covered(prefix, &cache, UserRole::VIEWER, "/apps"));
  const auto all_apps = build({{{UserRole::VIEWER, "GET"}, {"/apps/*"}}});
  EXPECT_TRUE(covered(all_apps, &cache, UserRole::VIEWER, "/apps"));
  EXPECT_TRUE(covered(all_apps, &cache, UserRole::VIEWER, "/apps/app_other/data"));
  EXPECT_FALSE(covered(all_apps, &cache, UserRole::VIEWER, "/areas"));
  EXPECT_FALSE(covered(all_apps, &cache, UserRole::VIEWER, "/components/c_top"));
  const auto any_type = build({{{UserRole::VIEWER, "GET"}, {"/*/*"}}});
  for (const char * list : {"/areas", "/components", "/apps", "/functions"}) {
    EXPECT_TRUE(covered(any_type, &cache, UserRole::VIEWER, list)) << list;
  }
  EXPECT_FALSE(covered(any_type, &cache, UserRole::VIEWER, "/faults"));
  // A family the lists have not opened is not covered by any entity entry.
  const auto every_entity = build({{{UserRole::VIEWER, "GET"}, {"/*/*"}}});
  EXPECT_FALSE(covered(every_entity, &cache, UserRole::VIEWER, "/apps/app_deep/bulk-data"));
}

TEST(RolePolicyTree, AWriteNeedsTheReadThatCoversItsAddress) {
  const auto cache_owner = tree();
  const auto & cache = *cache_owner;
  const Lists lists = {{{UserRole::VIEWER, "GET"}, {"/faults"}},
                       {{UserRole::OPERATOR, "GET"}, {"/areas/a1"}},
                       {{UserRole::OPERATOR, "POST"}, kClosed},
                       {{UserRole::OPERATOR, "PUT"}, kClosed},
                       {{UserRole::OPERATOR, "DELETE"}, {"/apps/app_deep/faults", "/apps/app_loose/faults"}}};
  const auto policy = build(lists);
  const auto remove = [&](const std::string & path) {
    return policy.allows(UserRole::OPERATOR, "DELETE", policy.classify("DELETE", std::string(kPrefix) + path), &cache);
  };
  EXPECT_TRUE(remove("/apps/app_deep/faults/F"));
  EXPECT_FALSE(remove("/apps/app_loose/faults/F"));
  EXPECT_FALSE(remove("/apps/app_other/faults/F"));
}

TEST(RolePolicyStartup, HybridFallbackWithANarrowedList) {
  auto env = closed_env();
  env.hybrid_fallback_cause = "the manifest at /x.yaml failed to load";
  const auto message = refusal({{{UserRole::VIEWER, "GET"}, {"/areas/a1"}}}, env);
  EXPECT_NE(message.find("hybrid discovery fell back to runtime_only"), std::string::npos) << message;
  EXPECT_NE(message.find("failed to load"), std::string::npos) << message;
  EXPECT_NE(message.find("auth.roles.viewer.GET"), std::string::npos) << message;
  EXPECT_EQ(refusal({}, env), "");
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "GET"}, {"/**"}}}, env), "");
}

TEST(RolePolicyStartup, RuntimeOnlyWarnsOnceForEachAppAndAreaEntry) {
  auto env = closed_env();
  env.runtime_only_discovery = true;
  const Lists lists = {
      {{UserRole::VIEWER, "GET"},
       {"/apps/battery", "/areas/navigation", "/components/host", "/apps/*", "/areas/*", "/**/data", "/faults"}}};
  const RolePolicy policy(make(lists), routes(), env);
  ASSERT_EQ(policy.warnings().size(), 3u);
  EXPECT_NE(policy.warnings()[0].find("/apps/battery"), std::string::npos);
  EXPECT_NE(policy.warnings()[1].find("/areas/navigation"), std::string::npos);
  EXPECT_NE(policy.warnings()[2].find("/areas/*"), std::string::npos);
  const RolePolicy quiet(make(lists), routes(), closed_env());
  EXPECT_TRUE(quiet.warnings().empty());
}

TEST(RolePolicyStartup, WholeEntityWriteMatchedByAWholeEntityRead) {
  const Lists lists = {{{UserRole::VIEWER, "GET"}, {"/faults"}},
                       {{UserRole::OPERATOR, "GET"}, {"/components/c"}},
                       {{UserRole::OPERATOR, "POST"}, {"/components/c"}},
                       {{UserRole::OPERATOR, "PUT"}, kClosed},
                       {{UserRole::OPERATOR, "DELETE"}, kClosed}};
  EXPECT_EQ(refusal(lists), "");
  const Lists by_area = {{{UserRole::VIEWER, "GET"}, {"/faults"}},
                         {{UserRole::OPERATOR, "GET"}, {"/areas/a"}},
                         {{UserRole::OPERATOR, "POST"}, {"/components/c", "/apps/x"}},
                         {{UserRole::OPERATOR, "PUT"}, kClosed},
                         {{UserRole::OPERATOR, "DELETE"}, kClosed}};
  EXPECT_EQ(refusal(by_area), "");
}

TEST(RolePolicyStartup, EntityEntriesStart) {
  EXPECT_EQ(refusal({{{UserRole::VIEWER, "GET"},
                      {"/apps/x/data", "/areas/navigation", "/components/c*", "/*/y", "/functions/*/status"}}}),
            "");
  const Lists operator_example = {
      {{UserRole::VIEWER, "GET"}, {"/faults"}},
      {{UserRole::OPERATOR, "GET"}, {"/areas/navigation/faults", "/apps/diagnostics/operations"}},
      {{UserRole::OPERATOR, "POST"}, {"/apps/diagnostics/operations"}},
      {{UserRole::OPERATOR, "PUT"}, kClosed},
      {{UserRole::OPERATOR, "DELETE"}, {"/apps/diagnostics/operations"}}};
  EXPECT_NE(refusal(operator_example).find("above the role's level"), std::string::npos);
}
