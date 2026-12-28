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

#include "ros2_medkit_gateway/core/auth/role_policy.hpp"

#include <algorithm>
#include <array>
#include <utility>

#include "ros2_medkit_gateway/core/auth/auth_requirement_policy.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"

namespace ros2_medkit_gateway::auth {

namespace {

constexpr std::array<UserRole, 3> kListedRoles = {UserRole::VIEWER, UserRole::OPERATOR, UserRole::CONFIGURATOR};
constexpr std::array<const char *, 4> kListedMethods = {"GET", "POST", "PUT", "DELETE"};
constexpr std::array<const char *, 4> kEntityTypes = {"areas", "components", "apps", "functions"};
constexpr std::array<const char *, 4> kServerRoutes = {"health", "version-info", "docs", "auth"};
constexpr std::array<const char *, 3> kPublicServerRoutes = {"/", "/health", "/version-info"};

// Families an entry may name. A family the gateway registers but that is not
// listed here is refused, so a route added later is closed until it is landed.
constexpr std::array<const char *, 17> kLandedEntityFamilies = {
    "data",          "data-categories", "data-groups", "operations",    "configurations", "faults",
    "logs",          "status",          "docs",        "components",    "subareas",       "contains",
    "subcomponents", "hosts",           "depends-on",  "is-located-on", "belongs-to"};
constexpr std::array<const char *, 1> kLandedGlobalFamilies = {"faults"};

template <typename Array>
bool contains(const Array & values, std::string_view value) {
  return std::any_of(values.begin(), values.end(), [&](const char * candidate) {
    return value == candidate;
  });
}

bool contains(const std::vector<std::string> & values, std::string_view value) {
  return std::find(values.begin(), values.end(), value) != values.end();
}

std::vector<std::string> split(std::string_view text, char separator) {
  std::vector<std::string> parts;
  size_t start = 0;
  while (true) {
    const size_t end = text.find(separator, start);
    if (end == std::string_view::npos) {
      parts.emplace_back(text.substr(start));
      return parts;
    }
    parts.emplace_back(text.substr(start, end - start));
    start = end + 1;
  }
}

std::string join_from(const std::vector<std::string> & parts, size_t first) {
  std::string joined;
  for (size_t i = first; i < parts.size(); ++i) {
    if (i > first) {
      joined += '/';
    }
    joined += parts[i];
  }
  return joined;
}

bool is_param(const std::string & segment) {
  return segment.size() > 2 && segment.front() == '{' && segment.back() == '}';
}

std::string param_name(const std::string & segment) {
  return segment.substr(1, segment.size() - 2);
}

// `*` matches any run of characters, including none. Every other character is literal.
bool wildcard_match(std::string_view pattern, std::string_view text) {
  size_t p = 0;
  size_t t = 0;
  size_t star = std::string_view::npos;
  size_t resume = 0;
  while (t < text.size()) {
    if (p < pattern.size() && pattern[p] == '*') {
      star = p++;
      resume = t;
    } else if (p < pattern.size() && pattern[p] == text[t]) {
      ++p;
      ++t;
    } else if (star != std::string_view::npos) {
      p = star + 1;
      t = ++resume;
    } else {
      return false;
    }
  }
  while (p < pattern.size() && pattern[p] == '*') {
    ++p;
  }
  return p == pattern.size();
}

// Resource IDs are compared without a leading or a trailing slash.
std::string normalize_resource(const std::string & value) {
  const size_t first = value.find_first_not_of('/');
  if (first == std::string::npos) {
    return std::string();
  }
  const size_t last = value.find_last_not_of('/');
  return value.substr(first, last - first + 1);
}

// A data id may carry a member prefix, `member:topic`. A topic name holds no `:`, so the
// first one is the separator, and the topic half is compared like a bare id.
std::string normalize_data_resource(const std::string & value) {
  const size_t colon = value.find(':');
  if (colon == std::string::npos) {
    return normalize_resource(value);
  }
  return value.substr(0, colon + 1) + normalize_resource(value.substr(colon + 1));
}

// Capture groups of a route pattern, in order.
std::vector<std::string> capture_groups(const std::string & regex) {
  std::vector<std::string> groups;
  for (size_t i = 0; i < regex.size(); ++i) {
    if (regex[i] == '\\') {
      ++i;
    } else if (regex[i] == '(' && (i + 1 >= regex.size() || regex[i + 1] != '?')) {
      const size_t close = regex.find(')', i);
      if (close == std::string::npos) {
        break;
      }
      groups.push_back(regex.substr(i + 1, close - i - 1));
      i = close;
    }
  }
  return groups;
}

bool all_wildcard(std::string_view pattern) {
  return !pattern.empty() && pattern.find_first_not_of('*') == std::string_view::npos;
}

bool type_matches(std::string_view entry_type, std::string_view entity_type) {
  return entry_type == "*" || entry_type == entity_type;
}

using EntityKey = std::pair<std::string, std::string>;  // (type name, id)

std::optional<SovdEntityType> entity_type_of(std::string_view name) {
  if (name == "areas") {
    return SovdEntityType::AREA;
  }
  if (name == "components") {
    return SovdEntityType::COMPONENT;
  }
  if (name == "apps") {
    return SovdEntityType::APP;
  }
  if (name == "functions") {
    return SovdEntityType::FUNCTION;
  }
  return std::nullopt;
}

const char * type_name_of(SovdEntityType type) {
  switch (type) {
    case SovdEntityType::AREA:
      return "areas";
    case SovdEntityType::COMPONENT:
      return "components";
    case SovdEntityType::APP:
      return "apps";
    case SovdEntityType::FUNCTION:
      return "functions";
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
      break;
  }
  return "";
}

// The entity and everything above it, read from one cache state.
std::vector<EntityKey> lineage_of(const ThreadSafeEntityCache & tree, const std::string & type,
                                  const std::string & id) {
  const auto start = entity_type_of(type);
  if (!start) {
    return {{type, id}};
  }
  std::vector<EntityKey> keys;
  for (const auto & [ancestor_type, ancestor_id] : tree.get_lineage(*start, id)) {
    keys.emplace_back(type_name_of(ancestor_type), ancestor_id);
  }
  return keys;
}

bool is_listed_method(std::string_view method) {
  return contains(kListedMethods, method);
}

std::string param_label(UserRole role, const std::string & method) {
  return "auth.roles." + role_to_string(role) + "." + method;
}

[[noreturn]] void fail(const std::string & subject, const std::string & phrase, const std::string & detail) {
  std::string message = subject + ": " + phrase;
  if (!detail.empty()) {
    message += " (" + detail + ")";
  }
  throw PolicyConfigError(message);
}

[[noreturn]] void fail_entry(const std::string & param, const std::string & entry, const std::string & phrase,
                             const std::string & detail) {
  fail(param + " entry \"" + entry + "\"", phrase, detail);
}

}  // namespace

// What one decision needs besides the address: the entity tree, and whether the
// ids in the address are patterns of an entry under test rather than a request.
struct RolePolicy::Context {
  const ThreadSafeEntityCache * tree{nullptr};
  bool pattern_ids{false};
  std::string pattern_type;  // type of the entry under test when the address is a descendant of it
  mutable bool lineage_ready{false};
  mutable std::vector<EntityKey> lineage;
};

RolePolicy::RolePolicy(RoleLists lists, std::vector<RouteShape> routes, const Environment & env)
  : lists_(std::move(lists)), api_prefix_(env.api_prefix) {
  shapes_.reserve(routes.size());
  for (auto & route : routes) {
    Shape shape;
    shape.route = std::move(route);
    try {
      shape.pattern = std::regex(shape.route.regex_path);
    } catch (const std::regex_error & e) {
      fail("route " + shape.route.method + " " + shape.route.openapi_path, "route pattern does not compile", e.what());
    }

    const auto segments = split(shape.route.openapi_path.substr(shape.route.openapi_path.empty() ? 0 : 1), '/');
    for (const auto & segment : segments) {
      if (is_param(segment)) {
        shape.params.push_back(param_name(segment));
      }
    }
    shape.templ.min_role = shape.route.min_role;
    const auto groups = capture_groups(shape.route.regex_path);
    const std::string & path = shape.route.openapi_path;

    if (path == "/{entity_path}/docs") {
      shape.docs_subtree = true;
      has_docs_subtree_ = true;
    } else if (path == "/" || contains(kServerRoutes, segments[0])) {
      shape.templ.kind = AddressKind::kServer;
      shape.templ.server_route = path;
    } else if (contains(kEntityTypes, segments[0]) && segments.size() == 1) {
      shape.templ.kind = AddressKind::kEntityList;
      shape.templ.entity_type = segments[0];
    } else if (contains(kEntityTypes, segments[0]) && segments.size() >= 2 && is_param(segments[1])) {
      shape.templ.entity_type = segments[0];
      shape.entity_param = param_name(segments[1]);
      for (size_t i = 3; i < segments.size(); ++i) {
        if (is_param(segments[i]) &&
            (param_name(segments[i]) == "subarea_id" || param_name(segments[i]) == "subcomponent_id")) {
          shape.two_entity = true;
        }
      }
      if (shape.two_entity) {
        shape.templ.entity_type.clear();
      } else {
        shape.templ.kind = AddressKind::kEntity;
        shape.templ.family = segments.size() >= 3 ? segments[2] : std::string();
        if (segments.size() >= 4) {
          shape.has_resource = true;
          if (is_param(segments[3])) {
            shape.resource_param = param_name(segments[3]);
            shape.resource_single = group_is_single_segment(shape, groups);
          } else {
            shape.resource_literal = segments[3];
          }
        }
        if (!shape.templ.family.empty() && !contains(entity_families_, shape.templ.family)) {
          entity_families_.push_back(shape.templ.family);
        }
      }
    } else {
      shape.templ.kind = AddressKind::kGlobal;
      shape.templ.family = segments[0];
      if (segments.size() >= 2) {
        shape.has_resource = true;
        if (is_param(segments[1])) {
          shape.resource_param = param_name(segments[1]);
          shape.resource_single = group_is_single_segment(shape, groups);
        } else {
          shape.resource_literal = segments[1];
        }
      }
      if (!contains(global_families_, shape.templ.family)) {
        global_families_.push_back(shape.templ.family);
      }
    }
    shapes_.push_back(std::move(shape));
  }

  assign_read_levels();
  check(env);
}

void RolePolicy::assign_read_levels() {
  for (auto & shape : shapes_) {
    if (shape.route.method == "GET") {
      shape.templ.read_min_role = shape.route.min_role;
      continue;
    }
    // The GET route on the same family and resource, else on the family's collection.
    const Shape * collection = nullptr;
    const Shape * exact = nullptr;
    for (const auto & candidate : shapes_) {
      if (candidate.route.method != "GET" || candidate.docs_subtree || candidate.two_entity ||
          candidate.templ.kind != shape.templ.kind || candidate.templ.entity_type != shape.templ.entity_type ||
          candidate.templ.family != shape.templ.family) {
        continue;
      }
      if (!candidate.has_resource) {
        collection = collection == nullptr ? &candidate : collection;
      } else if (shape.has_resource && candidate.resource_param.empty() == shape.resource_param.empty() &&
                 candidate.resource_literal == shape.resource_literal) {
        exact = exact == nullptr ? &candidate : exact;
      }
    }
    const Shape * reader = exact != nullptr ? exact : collection;
    if (reader != nullptr) {
      shape.templ.read_min_role = reader->route.min_role;
    }
  }
}

// The router captures the resource parameter as one path segment.
bool RolePolicy::group_is_single_segment(const Shape & shape, const std::vector<std::string> & groups) {
  for (size_t i = 0; i < shape.params.size() && i < groups.size(); ++i) {
    if (shape.params[i] == shape.resource_param) {
      return groups[i] == "[^/]+";
    }
  }
  return false;
}

bool RolePolicy::hide_inaccessible() const {
  return lists_.hide_inaccessible;
}

bool RolePolicy::is_default() const {
  return !any_narrowed_ && !lists_.hide_inaccessible;
}

bool RolePolicy::narrowed(UserRole role) const {
  const auto role_lists = compiled_.find(role);
  if (role_lists == compiled_.end()) {
    return false;
  }
  return std::any_of(role_lists->second.begin(), role_lists->second.end(), [](const auto & method_list) {
    return !method_list.second.is_default;
  });
}

const RolePolicy::RoleList & RolePolicy::list_of(UserRole role, std::string_view method) const {
  static const RoleList kDefaultList;
  const auto role_lists = compiled_.find(role);
  if (role_lists == compiled_.end()) {
    return kDefaultList;
  }
  const auto found = role_lists->second.find(std::string(method));
  return found == role_lists->second.end() ? kDefaultList : found->second;
}

Address RolePolicy::classify(std::string_view method, std::string_view path) const {
  return classify_inner(method, path, 0);
}

Address RolePolicy::classify_inner(std::string_view method, std::string_view path, int depth) const {
  Address unknown;
  if (path.substr(0, api_prefix_.size()) != api_prefix_) {
    return unknown;
  }
  const std::string rest(path.substr(api_prefix_.size()));

  for (const auto & shape : shapes_) {
    if (shape.route.method != method) {
      continue;
    }
    std::smatch match;
    if (!std::regex_match(rest, match, shape.pattern)) {
      continue;
    }

    if (shape.docs_subtree) {
      if (depth > 0 || match.size() < 2) {
        return unknown;
      }
      Address documented = classify_inner("GET", api_prefix_ + match[1].str(), depth + 1);
      documented.docs = true;
      documented.min_role = shape.route.min_role;
      return documented;
    }

    Address address = shape.templ;
    if (address.kind == AddressKind::kServer || address.kind == AddressKind::kEntityList) {
      return address;
    }
    auto captured = [&](const std::string & name) -> std::string {
      if (shape.params.size() + 1 != match.size()) {
        return std::string();
      }
      for (size_t i = 0; i < shape.params.size(); ++i) {
        if (shape.params[i] == name) {
          return match[i + 1].str();
        }
      }
      return std::string();
    };
    if (address.kind == AddressKind::kEntity) {
      address.entity_id = captured(shape.entity_param);
    }
    if (shape.has_resource && (address.kind == AddressKind::kEntity || address.kind == AddressKind::kGlobal)) {
      const std::string raw = shape.resource_param.empty() ? shape.resource_literal : captured(shape.resource_param);
      address.resource_id = address.family == "data" ? normalize_data_resource(raw) : normalize_resource(raw);
    }
    return address;
  }
  return unknown;
}

bool RolePolicy::covers(const Entry & entry, const Address & address, const Context & ctx) const {
  switch (entry.kind) {
    case EntryKind::kAll:
      return true;
    case EntryKind::kGlobal:
      return address.kind == AddressKind::kGlobal && address.family == entry.family &&
             (!entry.has_resource || covers_resource(entry, address));
    case EntryKind::kEntityFamily: {
      if (address.kind != AddressKind::kEntity) {
        return false;
      }
      if (entry.family == "docs" ? !address.docs : address.family != entry.family) {
        return false;
      }
      const bool type_ok = entry.type == "**" || type_matches(entry.type, address.entity_type);
      const bool id_ok = entry.type == "**" || wildcard_match(entry.id, address.entity_id);
      return type_ok && id_ok && (!entry.has_resource || covers_resource(entry, address));
    }
    case EntryKind::kEntityWhole:
      return covers_whole_entity(entry, address, ctx);
  }
  return false;
}

// A resource entry covers one resource and its sub-routes; the collection has no resource ID.
bool RolePolicy::covers_resource(const Entry & entry, const Address & address) {
  return !address.resource_id.empty() && wildcard_match(entry.resource, address.resource_id);
}

// A whole-entity entry covers the entity, its landed families and every entity below it.
bool RolePolicy::covers_whole_entity(const Entry & entry, const Address & address, const Context & ctx) const {
  if (address.kind == AddressKind::kEntityList) {
    return all_wildcard(entry.id) && type_matches(entry.type, address.entity_type);
  }
  if (address.kind != AddressKind::kEntity ||
      (!address.family.empty() && !contains(kLandedEntityFamilies, address.family))) {
    return false;
  }
  const std::string & subject_type = ctx.pattern_type.empty() ? address.entity_type : ctx.pattern_type;
  if (type_matches(entry.type, subject_type) && wildcard_match(entry.id, address.entity_id)) {
    return true;
  }
  if (ctx.pattern_ids) {
    // Startup sees no tree: a literal entity may sit below an area or a component.
    const bool literal = address.entity_id.find('*') == std::string::npos;
    const bool grouping = entry.type == "*" || entry.type == "areas" || entry.type == "components";
    const bool below = subject_type == "apps" || subject_type == "components" ||
                       (subject_type == "areas" && entry.type != "components");
    return literal && grouping && below;
  }
  if (ctx.tree == nullptr || address.kind != AddressKind::kEntity) {
    return false;
  }
  if (!ctx.lineage_ready) {
    ctx.lineage = lineage_of(*ctx.tree, address.entity_type, address.entity_id);
    ctx.lineage_ready = true;
  }
  return std::any_of(ctx.lineage.begin(), ctx.lineage.end(), [&](const EntityKey & ancestor) {
    return type_matches(entry.type, ancestor.first) && wildcard_match(entry.id, ancestor.second);
  });
}

bool RolePolicy::covers_any(const RoleList & list, const Address & address, const Context & ctx) const {
  return std::any_of(list.entries.begin(), list.entries.end(), [&](const Entry & entry) {
    return covers(entry, address, ctx);
  });
}

bool RolePolicy::admits(UserRole role, const Address & address) const {
  if (address.min_role.has_value()) {
    return static_cast<int>(*address.min_role) <= static_cast<int>(role);
  }
  return address.kind != AddressKind::kUnknown;
}

bool RolePolicy::allowed_by_lists(UserRole role, std::string_view method, const Address & address,
                                  const Context & ctx) const {
  const RoleList & list = list_of(role, method);
  if (list.is_default || covers_any(list, address, ctx)) {
    return true;
  }
  if (role == UserRole::VIEWER) {
    return false;
  }
  const auto weaker = static_cast<UserRole>(static_cast<int>(role) - 1);
  return admits(weaker, address) && allowed_by_lists(weaker, method, address, ctx);
}

bool RolePolicy::grants_cover(UserRole role, std::string_view method, const Address & address,
                              const Context & ctx) const {
  const RoleList & list = list_of(role, method);
  if (list.is_default || covers_any(list, address, ctx)) {
    return true;
  }
  if (role == UserRole::VIEWER) {
    return false;
  }
  const auto weaker = static_cast<UserRole>(static_cast<int>(role) - 1);
  // Admission is judged against the route that reads the address, not the write.
  Address reading = address;
  if (address.read_min_role.has_value()) {
    reading.min_role = address.read_min_role;
  }
  const bool admitted = !address.read_min_role.has_value() || admits(weaker, reading);
  return admitted && grants_cover(weaker, method, address, ctx);
}

const std::vector<std::string> & RolePolicy::warnings() const {
  return warnings_;
}

bool RolePolicy::allows(UserRole role, std::string_view method, const Address & address,
                        const ThreadSafeEntityCache * tree) const {
  if (role == UserRole::ADMIN || address.kind == AddressKind::kServer || !is_listed_method(method) || !any_narrowed_) {
    return true;
  }
  Context ctx;
  ctx.tree = tree;
  if (!allowed_by_lists(role, method, address, ctx)) {
    return false;
  }
  return method == "GET" || !narrowed(role) || grants_cover(role, "GET", address, ctx);
}

// The route has a resource position and, when that position is a literal, the entry can match it.
bool RolePolicy::names_resource(const Entry & entry, const Shape & shape) {
  if (!shape.has_resource) {
    return false;
  }
  if (shape.resource_param.empty()) {
    return wildcard_match(entry.resource, shape.resource_literal);
  }
  const bool slash_in_single_segment = shape.resource_single && entry.resource.find('/') != std::string::npos;
  return !slash_in_single_segment;
}

// The resource a write entry can reach on this route, as a pattern.
std::string RolePolicy::reached_resource(const Entry & entry, const Shape & shape) {
  if (!shape.has_resource) {
    return std::string();
  }
  if (shape.resource_param.empty()) {
    return shape.resource_literal;
  }
  return entry.has_resource ? entry.resource : std::string();
}

bool RolePolicy::can_reach(const Entry & entry, const Shape & shape) const {
  switch (entry.kind) {
    case EntryKind::kAll:
      return true;
    case EntryKind::kGlobal:
      return shape.templ.kind == AddressKind::kGlobal && shape.templ.family == entry.family &&
             (!entry.has_resource || names_resource(entry, shape));
    case EntryKind::kEntityFamily:
      if (entry.family == "docs") {
        return shape.docs_subtree && !entry.has_resource;
      }
      return shape.templ.kind == AddressKind::kEntity && shape.templ.family == entry.family &&
             (entry.type == "**" || entry.type == "*" || entry.type == shape.templ.entity_type) &&
             (!entry.has_resource || names_resource(entry, shape));
    case EntryKind::kEntityWhole:
      return ((shape.templ.kind == AddressKind::kEntity &&
               (shape.templ.family.empty() || contains(kLandedEntityFamilies, shape.templ.family))) ||
              (shape.templ.kind == AddressKind::kEntityList && all_wildcard(entry.id))) &&
             type_matches(entry.type, shape.templ.entity_type);
  }
  return false;
}

RolePolicy::Entry RolePolicy::parse_entry(const std::string & param, const std::string & text) const {
  constexpr const char * kNoParse = "entry does not parse";
  Entry entry;
  entry.text = text;
  if (text.empty() || text.front() != '/') {
    fail_entry(param, text, kNoParse, "an entry starts with \"/\"");
  }
  if (text == "/**") {
    entry.kind = EntryKind::kAll;
    return entry;
  }
  if (text == "/") {
    fail_entry(param, text, kNoParse, "\"/\" alone names nothing; use \"/**\" for every address");
  }
  if (text == api_prefix_ || text.rfind(api_prefix_ + "/", 0) == 0) {
    fail_entry(param, text, kNoParse, "entries are relative to " + api_prefix_ + ", leave the prefix out");
  }
  const auto segments = split(std::string_view(text).substr(1), '/');
  if (std::any_of(segments.begin(), segments.end(), [](const std::string & s) {
        return s.empty();
      })) {
    fail_entry(param, text, kNoParse, "empty path segment");
  }
  const std::string & first = segments[0];
  if (contains(kServerRoutes, first)) {
    fail_entry(param, text, kNoParse, "\"" + first + "\" is a server route, outside the role lists");
  }

  auto set_entity_family = [&](size_t family_index) {
    entry.kind = EntryKind::kEntityFamily;
    entry.family = segments[family_index];
    if (entry.family != "docs" && !contains(entity_families_, entry.family)) {
      fail_entry(param, text, kNoParse, "unknown family \"" + entry.family + "\"");
    }
    if (segments.size() > family_index + 1) {
      entry.has_resource = true;
      entry.resource = join_from(segments, family_index + 1);
      if (entry.family == "data") {
        entry.resource = normalize_data_resource(entry.resource);
      }
    }
  };

  if (first == "**") {
    if (segments.size() < 2) {
      fail_entry(param, text, kNoParse, "\"**\" needs a family after it");
    }
    entry.type = "**";
    entry.id = "**";
    set_entity_family(1);
  } else if (first == "*" || contains(kEntityTypes, first)) {
    if (segments.size() < 2) {
      fail_entry(param, text, kNoParse, "an entity list needs an id pattern, for example \"/" + first + "/*\"");
    }
    entry.type = first;
    entry.id = segments[1];
    if (entry.id.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-*") !=
        std::string::npos) {
      fail_entry(param, text, kNoParse,
                 "an entity id pattern holds letters, digits, \"_\", \"-\" and \"*\"; got \"" + entry.id + "\"");
    }
    if (segments.size() == 2) {
      entry.kind = EntryKind::kEntityWhole;
    } else {
      set_entity_family(2);
    }
  } else if (contains(global_families_, first)) {
    entry.kind = EntryKind::kGlobal;
    entry.family = first;
    if (segments.size() > 1) {
      entry.has_resource = true;
      entry.resource = join_from(segments, 1);
    }
  } else {
    fail_entry(param, text, kNoParse, "unknown entity type or global route \"" + first + "\"");
  }
  return entry;
}

void RolePolicy::check(const Environment & env) {
  constexpr const char * kNeedsAuth = "role lists need authentication on every request";
  constexpr const char * kUnknownKey = "unknown key under auth.roles";
  constexpr const char * kAboveCeiling = "entry is above the role's level";
  constexpr const char * kWiderThanRead = "write is wider than read";
  constexpr const char * kNoEffect = "list has no effect";
  constexpr const char * kNotSupported = "entry form not supported yet";
  constexpr const char * kFlagUnavailable = "hide_inaccessible is not available yet";
  constexpr const char * kHybridFallback = "hybrid discovery fell back to runtime_only";
  constexpr const char * kPublicBypass = "public route bypasses the role lists";

  // Parse every list first, so a syntax error is found whichever rule would have fired next.
  std::string first_narrowed;
  for (const auto & [role, methods] : lists_.entries) {
    if (role == UserRole::ADMIN) {
      fail("auth.roles.admin", kUnknownKey, "admin takes no entries");
    }
    for (const auto & method_list : methods) {
      if (!contains(kListedMethods, method_list.first)) {
        fail(param_label(role, method_list.first), kUnknownKey, "methods are GET, POST, PUT and DELETE");
      }
    }
  }

  const auto given_list = [this](UserRole role, const char * method) -> const std::vector<std::string> * {
    const auto role_lists = lists_.entries.find(role);
    if (role_lists == lists_.entries.end()) {
      return nullptr;
    }
    const auto found = role_lists->second.find(method);
    return found == role_lists->second.end() ? nullptr : &found->second;
  };
  const auto lists_everything = [](const std::vector<std::string> & given) {
    return std::find(given.begin(), given.end(), "/**") != given.end();
  };

  // Rule: lists need authentication on every request.
  for (const UserRole role : kListedRoles) {
    for (const char * method : kListedMethods) {
      const auto * given = given_list(role, method);
      if (given != nullptr && !lists_everything(*given) && first_narrowed.empty()) {
        first_narrowed = param_label(role, method);
      }
    }
  }
  if (lists_.hide_inaccessible && first_narrowed.empty()) {
    first_narrowed = "auth.hide_inaccessible";
  }
  const bool every_request_authenticated = env.auth_enabled && env.require_auth_for == AuthRequirement::ALL;
  if (!first_narrowed.empty() && !every_request_authenticated) {
    const std::string state = !env.auth_enabled                               ? "authentication is off"
                              : env.require_auth_for == AuthRequirement::NONE ? "auth.require_auth_for is none"
                                                                              : "auth.require_auth_for is write";
    fail(first_narrowed, kNeedsAuth, state + "; set auth.enabled to true and auth.require_auth_for to \"all\"");
  }

  // Rule: syntax.
  for (const UserRole role : kListedRoles) {
    for (const char * method : kListedMethods) {
      RoleList compiled;
      const auto * given = given_list(role, method);
      if (given != nullptr) {
        compiled.is_default = false;
        for (const auto & text : *given) {
          if (text.empty()) {
            continue;
          }
          compiled.entries.push_back(parse_entry(param_label(role, method), text));
          if (compiled.entries.back().kind == EntryKind::kAll) {
            compiled.is_default = true;
          }
        }
      }
      any_narrowed_ = any_narrowed_ || !compiled.is_default;
      compiled_[role][method] = std::move(compiled);
    }
  }

  const auto reaches = [](UserRole role, const std::string & method, const Shape & shape) {
    return shape.route.method == method && shape.templ.kind != AddressKind::kServer &&
           shape.route.min_role.has_value() && static_cast<int>(*shape.route.min_role) <= static_cast<int>(role);
  };

  // Rule: an entry above the ceiling of the built-in table.
  for (const UserRole role : kListedRoles) {
    for (const char * method : kListedMethods) {
      const RoleList & list = list_of(role, method);
      for (const auto & entry : list.entries) {
        if (entry.kind == EntryKind::kAll) {
          continue;
        }
        const bool matchable = std::any_of(shapes_.begin(), shapes_.end(), [&](const Shape & shape) {
          return reaches(role, method, shape) && can_reach(entry, shape);
        });
        if (!matchable) {
          fail_entry(param_label(role, method), entry.text, kAboveCeiling,
                     "no " + std::string(method) + " route at the " + role_to_string(role) +
                         " level or below can match it");
        }
      }
    }
  }

  const auto supported = [&](const Entry & entry) {
    switch (entry.kind) {
      case EntryKind::kAll:
      case EntryKind::kEntityWhole:
        return true;
      case EntryKind::kGlobal:
        return contains(kLandedGlobalFamilies, entry.family);
      case EntryKind::kEntityFamily:
        return contains(kLandedEntityFamilies, entry.family);
    }
    return false;
  };

  // Rules 5 and 6 see route templates, not requests: the ids of an address are the entry's own patterns.
  Context startup_ctx;
  startup_ctx.pattern_ids = true;
  const Context template_ctx;

  // Rule: a write list reaching a route the role cannot read.
  for (const UserRole role : kListedRoles) {
    for (const char * method : {"POST", "PUT", "DELETE"}) {
      const RoleList & list = list_of(role, method);
      std::vector<Entry> effective = list.entries;
      if (list.is_default) {
        Entry all;
        all.text = "/**";
        effective = {all};
      }
      for (const auto & entry : effective) {
        if (!supported(entry)) {
          continue;
        }
        for (const auto & shape : shapes_) {
          if (shape.docs_subtree || !reaches(role, method, shape) || !can_reach(entry, shape)) {
            continue;
          }
          Address reached = shape.templ;
          reached.entity_id = entry.kind == EntryKind::kAll || entry.type == "**" ? "*" : entry.id;
          reached.resource_id = reached_resource(entry, shape);
          if (!grants_cover(role, "GET", reached, startup_ctx)) {
            fail_entry(param_label(role, method), entry.text, kWiderThanRead,
                       "it reaches " + std::string(method) + " " + shape.route.openapi_path +
                           ", which the GET lists of " + role_to_string(role) +
                           " do not grant; narrow this list or widen the GET list");
          }
        }
        // A whole area or component also reaches the entities below it.
        if (entry.kind == EntryKind::kEntityWhole && entry.type != "apps" && entry.type != "functions") {
          for (const char * ancestor : {"areas", "components"}) {
            if (!type_matches(entry.type, ancestor)) {
              continue;
            }
            Context below_ctx;
            below_ctx.pattern_ids = true;
            below_ctx.pattern_type = ancestor;
            for (const auto & shape : shapes_) {
              const bool landed = shape.templ.family.empty() || contains(kLandedEntityFamilies, shape.templ.family);
              const bool descendant = shape.templ.entity_type == "apps" || shape.templ.entity_type == "components" ||
                                      (shape.templ.entity_type == "areas" && std::string(ancestor) == "areas");
              if (shape.docs_subtree || !reaches(role, method, shape) || shape.templ.kind != AddressKind::kEntity ||
                  !landed || !descendant) {
                continue;
              }
              Address reached = shape.templ;
              reached.entity_id = entry.id;
              reached.resource_id = reached_resource(entry, shape);
              if (!grants_cover(role, "GET", reached, below_ctx)) {
                fail_entry(param_label(role, method), entry.text, kWiderThanRead,
                           "it reaches " + std::string(method) + " " + shape.route.openapi_path +
                               " of the entities below it, which the GET lists of " + role_to_string(role) +
                               " do not grant; narrow this list or widen the GET list");
              }
            }
          }
        }
      }
    }
  }

  // Rule: a narrowed list that changes nothing.
  for (const UserRole role : kListedRoles) {
    if (role == UserRole::VIEWER) {
      continue;
    }
    for (const char * method : kListedMethods) {
      if (list_of(role, method).is_default) {
        continue;
      }
      const auto weaker = static_cast<UserRole>(static_cast<int>(role) - 1);
      bool any_route = false;
      bool all_inherited = true;
      for (const auto & shape : shapes_) {
        if (!reaches(role, method, shape)) {
          continue;
        }
        any_route = true;
        if (!(admits(weaker, shape.templ) && allowed_by_lists(weaker, method, shape.templ, template_ctx))) {
          all_inherited = false;
          break;
        }
      }
      if (any_route && all_inherited) {
        std::string listed;
        for (const auto & entry : list_of(role, method).entries) {
          listed += listed.empty() ? "" : ", ";
          listed += entry.text;
        }
        fail(param_label(role, method) + " entries [" + listed + "]", kNoEffect,
             "the role already inherits every " + std::string(method) + " route at its level from " +
                 role_to_string(weaker) + "; narrow the weaker role's list instead");
      }
    }
  }

  // Rule: an entry form that has not landed.
  for (const UserRole role : kListedRoles) {
    for (const char * method : kListedMethods) {
      for (const auto & entry : list_of(role, method).entries) {
        if (!supported(entry)) {
          fail_entry(param_label(role, method), entry.text, kNotSupported,
                     "an entry may not name a family that is not open to lists");
        }
      }
    }
  }

  // Rule: hybrid discovery fell back, so the entities the lists name are not the ones declared.
  if (any_narrowed_ && !env.hybrid_fallback_cause.empty()) {
    fail(first_narrowed, kHybridFallback,
         env.hybrid_fallback_cause + "; fix discovery.manifest_path or leave the role lists at their defaults");
  }

  if (lists_.hide_inaccessible) {
    fail("auth.hide_inaccessible", kFlagUnavailable, "leave it unset or false");
  }

  // Rule: a public route is answered with no role, so it would be a hole through the lists.
  if (any_narrowed_ || lists_.hide_inaccessible) {
    for (const auto & raw : env.public_routes) {
      if (is_blank_public_route_entry(raw)) {
        continue;
      }
      const auto parsed = parse_public_route(raw);
      if (!parsed) {
        continue;
      }
      const Address address = classify(parsed->method, parsed->path);
      if (address.kind != AddressKind::kServer || !contains(kPublicServerRoutes, address.server_route)) {
        fail_entry("auth.public_routes", raw, kPublicBypass,
                   "with role lists only \"/\", \"/health\" and \"/version-info\" may be public");
      }
    }
  }

  if (env.runtime_only_discovery) {
    for (const UserRole role : kListedRoles) {
      for (const char * method : kListedMethods) {
        for (const auto & entry : list_of(role, method).entries) {
          const bool app = entry.kind != EntryKind::kGlobal && entry.type == "apps" && !all_wildcard(entry.id);
          const bool area = entry.kind != EntryKind::kGlobal && entry.type == "areas";
          if (app) {
            warnings_.push_back(param_label(role, method) + " entry \"" + entry.text +
                                "\" names an app; in runtime_only discovery an app id is the node name and can move "
                                "to another node");
          } else if (area) {
            warnings_.push_back(param_label(role, method) + " entry \"" + entry.text +
                                "\" names an area; runtime_only discovery has no areas, so it grants nothing");
          }
        }
      }
    }
  }
}

}  // namespace ros2_medkit_gateway::auth
