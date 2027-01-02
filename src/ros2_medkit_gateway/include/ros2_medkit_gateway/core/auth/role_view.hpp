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
#include <string>
#include <string_view>

#include "ros2_medkit_gateway/core/auth/role_policy.hpp"

namespace ros2_medkit_gateway::auth {

/// What one role may see in one request, decided by `RolePolicy`.
///
/// The entity set is one cache state: the one the request's decision read, or one read when a
/// question first needs it. Without the flag, and for admin, every question is answered "yes".
/// For a role whose own `GET` list is the default, only the `/docs` questions can say "no".
class RoleView {
 public:
  /// A view that hides nothing.
  RoleView() = default;

  /// `shared` is the role's view of the tree when the request's decision already read it.
  RoleView(const RolePolicy & policy, UserRole role, const ThreadSafeEntityCache * tree,
           VisibilityPtr shared = nullptr);

  /// The flag is on and the caller is a role whose own `GET` list is narrowed.
  bool filtering() const {
    return filtering_;
  }

  /// An entity the cache does not hold is decided by the policy on its own address.
  bool sees_entity(std::string_view type, std::string_view id) const;

  /// A `GET` of the collection or relation is not refused.
  bool sees_family(std::string_view type, std::string_view id, std::string_view family) const;

  bool sees_resource(std::string_view type, std::string_view id, std::string_view family,
                     std::string_view resource_id) const;

  /// The role's access to the resources of one collection, decided once for all of its elements.
  RolePolicy::Collection collection(std::string_view type, std::string_view id, std::string_view family) const;

  /// A `/docs` document is served to this caller as generated: no filter applies.
  bool describes_all() const;

  /// What separates this caller's `/docs` documents in the cache: the role when the flag is on,
  /// else empty.
  std::string docs_audience() const;

  /// The role may call `method` on `path` (without the API prefix).
  bool calls(std::string_view method, std::string_view path) const;

  /// The role can call the route `method openapi_path` on at least one address.
  bool may_ever_call(std::string_view method, std::string_view openapi_path) const;

  /// The tree state this view read, if it read one, is `generation`.
  bool read_at(uint64_t generation) const;

 private:
  const RolePolicy * policy_{nullptr};
  UserRole role_{UserRole::ADMIN};
  const ThreadSafeEntityCache * tree_{nullptr};
  bool filtering_{false};
  mutable VisibilityPtr visible_;
};

}  // namespace ros2_medkit_gateway::auth
