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

#include "ros2_medkit_fault_manager/core/capture_groups.hpp"

#include <algorithm>
#include <iterator>
#include <utility>

namespace ros2_medkit_fault_manager::core {

CaptureGroups::Admission CaptureGroups::admit(const std::string & code, const std::string & owner) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = groups_.find(code);
  if (it == groups_.end()) {
    Group group;
    group.primary = owner;
    group.owners.insert(owner);
    groups_.emplace(code, std::move(group));
    return Admission::kEnqueue;
  }
  Group & group = it->second;
  if (group.running && group.left.count(owner) > 0) {
    // Cleared and confirmed again (once more) while the run that it left still goes on.
    solo_.emplace(code, owner);
    return Admission::kEnqueue;
  }
  const bool is_new = group.owners.insert(owner).second;
  if (!group.running || is_new) {
    // Queued: its one job samples after this confirmation. Running and new: the record is written
    // from the sample being taken.
    return Admission::kJoined;
  }
  // A member confirms again while the capture of its earlier occurrence runs. It leaves the group and
  // gets a sample taken after this confirmation. Writing the running sample for it as well would put
  // a pre-clear sample on a record cleared and confirmed again since, which the clear promised gone;
  // the cost is that a record healing and failing again keeps no sample of the healed occurrence.
  group.owners.erase(owner);
  group.left.insert(owner);
  solo_.emplace(code, owner);
  return Admission::kEnqueue;
}

CaptureGroups::Start CaptureGroups::start(const std::string & code, const std::string & owner) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto solo = solo_.find({code, owner});
  if (solo != solo_.end()) {
    solo_.erase(solo);
    return Start::kAlone;
  }
  auto it = groups_.find(code);
  if (it == groups_.end()) {
    Group group;
    group.primary = owner;
    group.owners.insert(owner);
    group.running = true;
    groups_.emplace(code, std::move(group));
    return Start::kSample;
  }
  Group & group = it->second;
  group.owners.insert(owner);
  if (group.running) {
    return Start::kShared;  // the running job writes this record
  }
  group.running = true;
  return Start::kSample;
}

std::set<std::string> CaptureGroups::take_unwritten(const std::string & code, const std::string & sampler,
                                                    const std::set<std::string> & written) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::set<std::string> todo;
  auto it = groups_.find(code);
  if (it == groups_.end()) {
    if (written.count(sampler) == 0) {
      todo.insert(sampler);
    }
    return todo;
  }
  std::set_difference(it->second.owners.begin(), it->second.owners.end(), written.begin(), written.end(),
                      std::inserter(todo, todo.end()));
  if (todo.empty()) {
    groups_.erase(it);
  }
  return todo;
}

std::set<std::string> CaptureGroups::withdraw(const std::string & code, const std::string & owner) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::set<std::string> members;
  const auto solo = solo_.find({code, owner});
  if (solo != solo_.end()) {
    solo_.erase(solo);
    return members;
  }
  auto it = groups_.find(code);
  if (it != groups_.end() && !it->second.running && it->second.primary == owner) {
    members = std::move(it->second.owners);
    members.erase(owner);
    groups_.erase(it);
  }
  return members;
}

void CaptureGroups::drop(const std::string & code) {
  std::lock_guard<std::mutex> lock(mutex_);
  groups_.erase(code);
}

bool CaptureGroups::still_member(const std::string & code, const std::string & owner) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = groups_.find(code);
  return it == groups_.end() || it->second.owners.count(owner) > 0;
}

bool CaptureGroups::has_group(const std::string & code) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return groups_.count(code) > 0;
}

}  // namespace ros2_medkit_fault_manager::core
