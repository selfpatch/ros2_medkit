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

#include "ros2_medkit_gateway/core/auth/role_view.hpp"

#include <utility>

namespace ros2_medkit_gateway::auth {

RoleView::RoleView(const RolePolicy & policy, UserRole role, const ThreadSafeEntityCache * tree, VisibilityPtr shared)
  : policy_(&policy), role_(role), tree_(tree), filtering_(policy.filters(role)), visible_(std::move(shared)) {
}

bool RoleView::sees_entity(std::string_view type, std::string_view id) const {
  if (!filtering_) {
    return true;
  }
  if (tree_ == nullptr) {
    return false;
  }
  if (visible_ == nullptr) {
    visible_ = policy_->snapshot(role_, *tree_);
  }
  if (visible_->contains(type, id)) {
    return true;
  }
  if (visible_->knows(type, id)) {
    return false;
  }
  return policy_->may_read(role_, policy_->address_of(type, id, "", ""), tree_, &visible_);
}

bool RoleView::sees_family(std::string_view type, std::string_view id, std::string_view family) const {
  if (!filtering_) {
    return true;
  }
  return policy_->may_read(role_, policy_->address_of(type, id, family, ""), tree_, &visible_);
}

bool RoleView::sees_resource(std::string_view type, std::string_view id, std::string_view family,
                             std::string_view resource_id) const {
  if (!filtering_) {
    return true;
  }
  return policy_->may_read(role_, policy_->address_of(type, id, family, resource_id), tree_, &visible_);
}

RolePolicy::Collection RoleView::collection(std::string_view type, std::string_view id, std::string_view family) const {
  if (!filtering_) {
    return RolePolicy::Collection();
  }
  return policy_->collection_of(role_, type, id, family, tree_);
}

bool RoleView::describes_all() const {
  return policy_ == nullptr || !policy_->filters_docs(role_);
}

std::string RoleView::docs_audience() const {
  return policy_ != nullptr && policy_->hide_inaccessible() ? role_to_string(role_) : std::string();
}

bool RoleView::calls(std::string_view method, std::string_view path) const {
  if (describes_all()) {
    return true;
  }
  const Address address = policy_->classify(method, policy_->api_prefix() + std::string(path));
  // A templated resource ID such as `{config_id}` stands for any resource of the family.
  const std::string & resource = address.resource_id;
  if (resource.size() > 2 && resource.front() == '{' && resource.back() == '}') {
    return policy_->may_call_some_resource(role_, method, address, tree_, &visible_);
  }
  return policy_->may_call(role_, method, address, tree_, &visible_);
}

bool RoleView::may_ever_call(std::string_view method, std::string_view openapi_path) const {
  return describes_all() || policy_->may_ever_call(role_, method, openapi_path);
}

bool RoleView::read_at(uint64_t generation) const {
  return visible_ == nullptr || visible_->generation() == generation;
}

}  // namespace ros2_medkit_gateway::auth
