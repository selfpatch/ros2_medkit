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

#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"

#include <algorithm>
#include <functional>
#include <mutex>
#include <sstream>
#include <unordered_set>
#include <utility>

namespace ros2_medkit_gateway {

// ============================================================================
// Incremental reconcile primitives (in-place; reuse the existing stores)
// ============================================================================

template <typename T>
bool ThreadSafeEntityCache::reconcile(SlotStore<T> & store, FlatHashMap<std::string, uint32_t> & index,
                                      std::vector<T> && incoming) {
  bool changed = false;

  // Mark every currently-allocated slot as not-yet-seen. seen_ is sized to the
  // slot count; it only resize()s on the grow path below (steady state reuses
  // the reserved buffer). slot_count() includes dead slots, which is fine: dead
  // slots stay unseen and are skipped by the live-collect below.
  const size_t slot_count = store.slot_count();
  if (seen_.size() < slot_count) {
    seen_.assign(slot_count, 0u);
  } else {
    std::fill(seen_.begin(), seen_.begin() + static_cast<std::ptrdiff_t>(slot_count), 0u);
  }

  for (auto & e : incoming) {
    if (uint32_t * slot = index.find(e.id)) {
      const uint32_t s = *slot;
      seen_[s] = 1u;
      // Compare against current payload; only assign (and flag) on a real diff.
      if (!(store[s] == e)) {
        store.assign(s, std::move(e));
        changed = true;
      }
    } else {
      const uint32_t s = store.alloc_slot();
      // alloc_slot() may have appended a brand-new slot past seen_'s size.
      if (s >= seen_.size()) {
        seen_.resize(store.slot_count(), 0u);
      }
      seen_[s] = 1u;
      store.assign(s, std::move(e));
      // Read the id from the freshly-assigned slot, never from the moved-out e.
      index.insert_or_assign(store[s].id, s);
      changed = true;
    }
  }

  // Collect ids of live slots that were not re-seen; free them after iterating
  // so we never mutate the store while for_each_live walks it.
  dead_ids_.clear();
  store.for_each_live([&](uint32_t slot, const T & cur) {
    if (!seen_[slot]) {
      dead_ids_.push_back(cur.id);
    }
  });
  for (const auto & id : dead_ids_) {
    if (uint32_t * slot = index.find(id)) {
      const uint32_t s = *slot;
      index.erase(id);
      store.free(s);
      changed = true;
    }
  }
  dead_ids_.clear();

  return changed;
}

bool ThreadSafeEntityCache::patch_map(FlatHashMap<std::string, std::string> & map,
                                      std::unordered_map<std::string, std::string> && incoming) {
  bool changed = false;

  patch_dead_.clear();
  map.for_each([&](const std::string & k, const std::string &) {
    if (incoming.count(k) == 0) {
      patch_dead_.push_back(k);
    }
  });
  for (const auto & k : patch_dead_) {
    map.erase(k);
    changed = true;
  }
  patch_dead_.clear();

  for (auto & kv : incoming) {
    std::string * cur = map.find(kv.first);
    if (!cur) {
      map.insert_or_assign(kv.first, std::move(kv.second));
      changed = true;
    } else if (*cur != kv.second) {
      *cur = std::move(kv.second);
      changed = true;
    }
  }

  return changed;
}

void ThreadSafeEntityCache::refresh_grew() {
  const bool any_grew = areas_.grew() || components_.grew() || apps_.grew() || functions_.grew() ||
                        area_index_.grew() || component_index_.grew() || app_index_.grew() || function_index_.grew() ||
                        component_to_apps_.grew() || component_to_subcomponents_.grew() || area_to_components_.grew() ||
                        area_to_subareas_.grew() || function_to_apps_.grew() || function_to_components_.grew() ||
                        operation_index_.grew() || topic_type_cache_.grew() || node_to_app_.grew();
  if (any_grew) {
    grew_ = true;
    ++overflow_count_;
  }

  areas_.clear_grew();
  components_.clear_grew();
  apps_.clear_grew();
  functions_.clear_grew();
  area_index_.clear_grew();
  component_index_.clear_grew();
  app_index_.clear_grew();
  function_index_.clear_grew();
  component_to_apps_.clear_grew();
  component_to_subcomponents_.clear_grew();
  area_to_components_.clear_grew();
  area_to_subareas_.clear_grew();
  function_to_apps_.clear_grew();
  function_to_components_.clear_grew();
  operation_index_.clear_grew();
  topic_type_cache_.clear_grew();
  node_to_app_.clear_grew();
}

// ============================================================================
// Construction / capacity
// ============================================================================

ThreadSafeEntityCache::ThreadSafeEntityCache(size_t capacity) {
  reserve(capacity);
}

void ThreadSafeEntityCache::reserve(size_t capacity) {
  std::unique_lock lock(mutex_);

  // Capacity only ever grows. A smaller request would shrink seen_ (assign) and
  // capacity_ while the index containers (reserve never shrinks) would not,
  // breaking the documented "only grows" invariant; treat it as a no-op.
  if (capacity <= capacity_) {
    return;
  }

  areas_.reserve(capacity);
  components_.reserve(capacity);
  apps_.reserve(capacity);
  functions_.reserve(capacity);

  area_index_.reserve(capacity);
  component_index_.reserve(capacity);
  app_index_.reserve(capacity);
  function_index_.reserve(capacity);

  component_to_apps_.reserve(capacity);
  component_to_subcomponents_.reserve(capacity);
  area_to_components_.reserve(capacity);
  area_to_subareas_.reserve(capacity);
  function_to_apps_.reserve(capacity);
  function_to_components_.reserve(capacity);

  operation_index_.reserve(capacity);
  topic_type_cache_.reserve(capacity);
  node_to_app_.reserve(capacity);

  seen_.assign(capacity, 0u);
  dead_ids_.reserve(capacity);
  patch_dead_.reserve(capacity);

  capacity_ = capacity;
}

// ============================================================================
// Writer methods (exclusive lock)
// ============================================================================

namespace {
// A merge can change only a drop, without changing any served entity.
// Compare the actual peer ID mappings before accepting in-flight lists.
bool same_peer_routes(const PeerIdIndex & a, const PeerIdIndex & b) {
  if (a.peers.size() != b.peers.size()) {
    return false;
  }
  const auto same = [](const PeerIdIndex::Ids & left, const PeerIdIndex::Ids & right) {
    return left.admitted == right.admitted && left.dropped == right.dropped &&
           left.renamed.size() == right.renamed.size() &&
           std::all_of(left.renamed.begin(), left.renamed.end(), [&](const auto & pair) {
             const auto found = right.renamed.find(pair.first);
             return found != right.renamed.end() && found->second.id == pair.second.id;
           });
  };
  for (const auto & [name, left] : a.peers) {
    const auto it = b.peers.find(name);
    if (it == b.peers.end() || !same(left.areas, it->second.areas) || !same(left.functions, it->second.functions) ||
        !same(left.components, it->second.components) || !same(left.apps, it->second.apps)) {
      return false;
    }
  }
  return true;
}
}  // namespace

// Called under mutex_. Only direct area contributions have no replacement
// inventory in discovery. Validate the specific route on both sides of
// the refresh, including renames and subarea membership.
bool ThreadSafeEntityCache::same_area_component_owner(const std::shared_ptr<const PeerIdIndex> & previous,
                                                      const MemberRef & group, const std::string & peer,
                                                      const std::string & member, PeerCollection collection) const {
  const auto area_slot = area_index_.find(group.id);
  const auto component_slot = component_index_.find(member);
  if (!previous || !peer_id_index_ || !area_slot || !component_slot) {
    return false;
  }
  // An App with the same id in another area is not a member of this
  // component's area and cannot displace its direct resources.
  if (const auto app_slot = app_index_.find(member)) {
    const auto host_slot = component_index_.find(apps_[*app_slot].component_id);
    if (host_slot) {
      std::unordered_set<std::string> seen_areas;
      auto host_area = components_[*host_slot].area;
      while (!host_area.empty() && seen_areas.insert(host_area).second) {
        if (host_area == group.id) {
          return false;
        }
        const auto parent_slot = area_index_.find(host_area);
        host_area = parent_slot ? areas_[*parent_slot].parent_area_id : std::string{};
      }
    }
  }
  const auto & area = areas_[*area_slot];
  const auto & component = components_[*component_slot];
  // An explicit withdrawal supersedes the last list and any reply
  // still outstanding from that discovery interval.
  if (collection == PeerCollection::Operations) {
    if (component.area != group.id || component.peer_serves_operations == false) {
      return false;
    }
  } else if (component.peer_serves_data == false) {
    return false;
  }
  if (component.routed_to != peer ||
      std::find(area.contributors.begin(), area.contributors.end(), "peer:" + peer) == area.contributors.end()) {
    return false;
  }
  const auto area_name = peer_entity_id(area, peer);
  const auto component_name = peer_entity_id(component, peer);
  for (const auto & index : {previous, peer_id_index_}) {
    if (served_entity_id(index, SovdEntityType::AREA, peer, area_name) != group.id ||
        served_entity_id(index, SovdEntityType::COMPONENT, peer, component_name) != member) {
      return false;
    }
  }
  std::unordered_set<std::string> seen;
  auto parent = component.area;
  while (!parent.empty() && seen.insert(parent).second) {
    if (parent == group.id) {
      return true;
    }
    const auto slot = area_index_.find(parent);
    if (!slot) {
      break;
    }
    parent = areas_[*slot].parent_area_id;
  }
  return false;
}

// A legacy area list can be the sole declaration of a component topic.
// Check the specific area and its current inventory, including subareas,
// both when refreshing and when a request spans a refresh. Called under mutex_.
bool ThreadSafeEntityCache::reconcile_area_routes(const std::shared_ptr<const PeerIdIndex> & previous,
                                                  const MemberRef & group, const std::string & peer,
                                                  const PeerCollectionChanges & observed,
                                                  PeerCollectionChanges & retained) const {
  const auto routes_here = [&](const auto & entry) {
    const auto & route = entry.second;
    return route.area_peer == peer || std::any_of(route.members.begin(), route.members.end(), [&](const auto & id) {
             return same_area_component_owner(previous, group, peer, id);
           });
  };
  if (std::none_of(observed.bare_topics.begin(), observed.bare_topics.end(), routes_here) &&
      std::none_of(retained.bare_topics.begin(), retained.bare_topics.end(), routes_here)) {
    return false;
  }
  const auto slot = area_index_.find(group.id);
  if (!slot || !previous || !peer_id_index_) {
    return false;
  }
  const auto targets = peer_targets_of(areas_[*slot]);
  const auto target = std::find_if(targets.begin(), targets.end(), [&](const auto & entry) {
    return entry.peer == peer;
  });
  if (target == targets.end() || served_entity_id(previous, group.type, peer, target->id) != group.id ||
      served_entity_id(peer_id_index_, group.type, peer, target->id) != group.id) {
    return false;
  }
  bool changed = false;
  for (auto it = retained.bare_topics.begin(); it != retained.bare_topics.end();) {
    if (!routes_here(*it)) {
      ++it;
      continue;
    }
    for (const auto & member : it->second.members) {
      auto extra = retained.additional_topics.find(member);
      if (extra != retained.additional_topics.end()) {
        extra->second.erase(it->first);
        if (extra->second.empty()) {
          retained.additional_topics.erase(extra);
        }
      }
    }
    it = retained.bare_topics.erase(it);
    changed = true;
  }
  const auto data = area_declaration_locked(group.id);
  const auto same_member = [&](const auto & member) {
    const auto source = data.peer_sources.find(member);
    if (source == data.peer_sources.end()) {
      return same_area_component_owner(previous, group, peer, member);
    }
    const auto app = app_index_.find(member);
    if (!app || source->second != "peer:" + peer) {
      return false;
    }
    const auto name = peer_entity_id(apps_[*app], peer);
    return served_member_id(previous, peer, name) == member && served_member_id(peer_id_index_, peer, name) == member;
  };
  for (const auto & entry : observed.bare_topics) {
    const auto & [topic, route] = entry;
    if (!routes_here(entry) || data.local_directions.count(topic) ||
        !std::all_of(route.members.begin(), route.members.end(), same_member)) {
      continue;
    }
    const auto owners = data.owners_by_topic.find(topic);
    if (!route.area_peer.empty()) {
      if (targets.size() != 1 || owners != data.owners_by_topic.end() || data.peer_filtered_data) {
        continue;
      }
    } else {
      // The App inventory has no direct component topics. Keep that
      // component's role together with the same set of declared Apps.
      if (owners == data.owners_by_topic.end() ||
          !std::all_of(owners->second.begin(), owners->second.end(),
                       [&](const auto & id) {
                         return entry.second.includes(id);
                       }) ||
          std::any_of(route.members.begin(), route.members.end(), [&](const auto & id) {
            return data.peer_sources.count(id) &&
                   std::find(owners->second.begin(), owners->second.end(), id) == owners->second.end();
          })) {
        continue;
      }
    }
    retained.bare_topics[topic] = route;
    for (const auto & member : route.members) {
      if (auto it = observed.additional_topics.find(member);
          it != observed.additional_topics.end() && it->second.count(topic)) {
        retained.additional_topics[member][topic] = it->second.at(topic);
      }
    }
    changed = true;
  }
  return changed;
}

void ThreadSafeEntityCache::update_all(std::vector<Area> areas, std::vector<Component> components,
                                       std::vector<App> apps, std::vector<Function> functions,
                                       std::unordered_map<std::string, std::string> node_to_app,
                                       std::shared_ptr<const PeerIdIndex> peer_ids) {
  std::unique_lock lock(mutex_);
  // Replaced whether or not the entities changed: a drop alone is a change the
  // entity comparison below cannot see.
  const bool same_routes =
      peer_ids == peer_id_index_ || (peer_ids && peer_id_index_ && same_peer_routes(*peer_ids, *peer_id_index_));
  auto previous_index = std::move(peer_id_index_);
  peer_id_index_ = std::move(peer_ids);

  const auto has_changes = [](const PeerChanges & records) {
    return std::any_of(records.begin(), records.end(), [](const auto & entry) {
      return std::any_of(entry.second.begin(), entry.second.end(), [](const auto & peer) {
        return !peer.second.empty();
      });
    });
  };
  const bool areas_changed = reconcile(areas_, area_index_, std::move(areas));
  const bool components_changed = reconcile(components_, component_index_, std::move(components));
  bool changed = areas_changed || components_changed;
  changed |= reconcile(apps_, app_index_, std::move(apps));
  changed |= reconcile(functions_, function_index_, std::move(functions));
  changed |= patch_map(node_to_app_, std::move(node_to_app));
  if (changed || !same_routes) {
    ++declaration_;
  }
  if (changed) {
    rebuild_relationship_indexes();
  }
  // App inventories are replaced by discovery. A peer component's direct
  // ROS topics are learned only from its area list. Preserve those routes
  // while the same area and component declarations remain in force.
  PeerChanges direct;
  if (peer_id_index_ && previous_index) {
    for (auto & [group, peers] : data_changes_) {
      if (group.type != SovdEntityType::AREA) {
        continue;
      }
      for (auto & [peer, change] : peers) {
        const auto area = area_index_.find(group.id);
        if (!area || !served_entity_id(peer_id_index_, group.type, peer, peer_entity_id(areas_[*area], peer))) {
          continue;
        }
        auto & retained = direct[group][peer];
        retained.request = change.request;
        retained.carried = true;
        reconcile_area_routes(previous_index, group, peer, change, retained);
        for (const auto & [member, topics] : change.additional_topics) {
          if (same_area_component_owner(previous_index, group, peer, member)) {
            retained.additional_topics[member] = topics;
          }
        }
        // Only discarded changes should invalidate the document generation.
        if (retained.additional_topics == change.additional_topics && retained.bare_topics == change.bare_topics) {
          change.additional_topics.clear();
          change.bare_topics.clear();
        }
      }
    }
  }
  PeerChanges operations;
  // Component discovery does not replace a direct operation learned
  // through an area. Keep the listed paths and collisions on that route.
  for (auto & [group, peers] : operation_changes_) {
    if (group.type != SovdEntityType::AREA) {
      continue;
    }
    for (auto & [peer, change] : peers) {
      PeerCollectionChanges retained;
      for (const auto & [member, paths] : change.additional_operations) {
        if (!same_area_component_owner(previous_index, group, peer, member, PeerCollection::Operations)) {
          continue;
        }
        retained.additional_operations[member] = paths;
      }
      if (retained.additional_operations.empty()) {
        continue;
      }
      retained.request = change.request;
      retained.carried = true;
      retained.restores_operation_link = change.restores_operation_link;
      for (const auto & [name, providers] : change.shared_operations) {
        for (const auto & [id, path] : providers) {
          const auto it = retained.additional_operations.find(id.substr(0, id.find(':')));
          if (it != retained.additional_operations.end() && it->second.count(path)) {
            retained.shared_operations[name][id] = path;
          }
        }
      }
      if (retained.shared_operations == change.shared_operations) {
        change.shared_operations.clear();
        change.restores_operation_link = false;
      }
      operations[group][peer] = std::move(retained);
    }
  }
  // An unchanged refresh must not let an older outstanding request
  // overwrite a more recent complete answer, even an empty one.
  if (!changed && same_routes) {
    const auto keep_order = [](const PeerChanges & previous, PeerChanges & next) {
      for (const auto & [group, peers] : previous) {
        for (const auto & [peer, change] : peers) {
          auto & retained = next[group][peer];
          retained.request = change.request;
          retained.carried = true;
        }
      }
    };
    keep_order(data_changes_, direct);
    keep_order(operation_changes_, operations);
  }
  changed |= has_changes(data_changes_) || has_changes(operation_changes_);
  data_changes_ = std::move(direct);
  operation_changes_ = std::move(operations);

  if (!changed) {
    refresh_grew();
    return;
  }

  rebuild_operation_index();
  last_update_ = std::chrono::system_clock::now();
  refresh_grew();
  generation_.fetch_add(1, std::memory_order_release);
}

PeerCollectionChanges PeerCollectionChanges::begin() {
  static std::atomic<uint64_t> next{1};
  PeerCollectionChanges changes;
  changes.request = next.fetch_add(1, std::memory_order_relaxed);
  return changes;
}

PeerCollectionChanges
ThreadSafeEntityCache::begin_peer_collection(const std::shared_ptr<const PeerIdIndex> & merge) const {
  std::shared_lock lock(mutex_);
  auto request = PeerCollectionChanges::begin();
  if (merge && merge == peer_id_index_) {
    request.declaration = declaration_;
  }
  return request;
}

namespace {
// A peer-only parent is served from the merged view. After discovery a
// filtered collection can be empty, with the owner's explicit capability
// decision the only remaining distinction from a genuinely empty list.
bool single_peer_parent(const Component & component) {
  return component.routed_to.empty() && component.source.rfind("peer:", 0) == 0 && component.contributors.size() == 1 &&
         component.contributors.front() == component.source;
}

// Members have already been retargeted to this merge's unique IDs. Bare
// topic names occur only on a single graph, so these keys are disjoint.
PeerCollectionChanges combine_observations(const PeerObservations & observations,
                                           const std::unordered_set<std::string> & answered = {}) {
  PeerCollectionChanges result;
  for (const auto & [peer, change] : observations) {
    if (answered.count(peer)) {
      continue;
    }
    // Carried component routes alone do not confirm a new App list.
    if (change.request != 0 && !change.carried) {
      result.confirmed_peers.insert(peer);
    }
    result.withdrawn.insert(change.withdrawn.begin(), change.withdrawn.end());
    result.qualified.insert(change.qualified.begin(), change.qualified.end());
    result.unqualified.insert(change.unqualified.begin(), change.unqualified.end());
    result.bare_topics.insert(change.bare_topics.begin(), change.bare_topics.end());
    result.additional_topics.insert(change.additional_topics.begin(), change.additional_topics.end());
    result.additional_operations.insert(change.additional_operations.begin(), change.additional_operations.end());
    for (const auto & [name, providers] : change.shared_operations) {
      result.shared_operations[name].insert(providers.begin(), providers.end());
    }
  }
  return result;
}
}  // namespace

PeerCollectionChanges ThreadSafeEntityCache::retained_peer_changes(const std::shared_ptr<const PeerIdIndex> & merge,
                                                                   const MemberRef & group, PeerCollection collection,
                                                                   const std::unordered_set<std::string> & answered,
                                                                   uint64_t declaration) const {
  std::shared_lock lock(mutex_);
  if (!merge || (declaration ? declaration != declaration_ : merge != peer_id_index_)) {
    return {};
  }
  const auto & records = collection == PeerCollection::Data ? data_changes_ : operation_changes_;
  const auto it = records.find(group);
  return it == records.end() ? PeerCollectionChanges{} : combine_observations(it->second, answered);
}

void ThreadSafeEntityCache::observe_peer_collection(const std::shared_ptr<const PeerIdIndex> & merge,
                                                    const MemberRef & group, PeerCollection collection,
                                                    PeerObservations observations) const {
  if (observations.empty()) {
    return;
  }
  std::unique_lock lock(mutex_);
  if (!merge) {
    return;
  }
  auto & records = collection == PeerCollection::Data ? data_changes_ : operation_changes_;
  auto & by_peer = records[group];
  bool changed = false;
  for (auto & [peer, changes] : observations) {
    auto & current = by_peer[peer];
    if (current.request >= changes.request && current.request != 0) {
      continue;
    }
    const bool stale = changes.declaration ? changes.declaration != declaration_ : merge != peer_id_index_;
    if (stale) {
      // Revalidate area routes against the new declaration. Never
      // replay other changes against a different App inventory.
      if (group.type == SovdEntityType::AREA && collection == PeerCollection::Data) {
        changed |= reconcile_area_routes(merge, group, peer, changes, current);
        auto & live = current.additional_topics;
        for (auto it = live.begin(); it != live.end();) {
          if (same_area_component_owner(merge, group, peer, it->first) && !changes.additional_topics.count(it->first)) {
            it = live.erase(it);
            changed = true;
          } else {
            ++it;
          }
        }
        for (auto & [member, topics] : changes.additional_topics) {
          if (same_area_component_owner(merge, group, peer, member) && live[member] != topics) {
            live[member] = std::move(topics);
            changed = true;
          }
        }
        current.carried = current.carried || current.request == 0;
        current.request = changes.request;
      }
      continue;
    }
    if (changes.positive_only) {
      // Partial replies can reveal a collision before the first complete
      // list. Neither replace a complete observation nor advance its order.
      // An unchanged refresh carries only the request ordering barrier,
      // not a complete list for the new discovery interval.
      if (current.request == 0 || current.carried) {
        for (const auto & [member, paths] : changes.additional_operations) {
          current.additional_operations[member].insert(paths.begin(), paths.end());
        }
        for (const auto & [name, providers] : changes.shared_operations) {
          auto & known = current.shared_operations[name];
          const auto size = known.size();
          known.insert(providers.begin(), providers.end());
          changed |= known.size() != size;
        }
        changed |= changes.restores_operation_link && !current.restores_operation_link;
        current.restores_operation_link |= changes.restores_operation_link;
      }
      continue;
    }
    // Keep order and live IDs even if no document changes. Details for
    // an operation new to a visible group still come from discovery.
    changed |= current.withdrawn != changes.withdrawn || current.qualified != changes.qualified ||
               current.unqualified != changes.unqualified || current.additional_topics != changes.additional_topics ||
               current.bare_topics != changes.bare_topics || current.shared_operations != changes.shared_operations ||
               current.restores_operation_link != changes.restores_operation_link;
    current = std::move(changes);
  }
  // Scoped OpenAPI documents share this generation with the declaration.
  if (changed) {
    generation_.fetch_add(1, std::memory_order_release);
  }
}

std::shared_ptr<const PeerIdIndex> ThreadSafeEntityCache::get_peer_id_index() const {
  std::shared_lock lock(mutex_);
  return peer_id_index_;
}

void ThreadSafeEntityCache::update_areas(std::vector<Area> areas) {
  std::unique_lock lock(mutex_);
  if (!reconcile(areas_, area_index_, std::move(areas))) {
    refresh_grew();
    return;
  }
  ++declaration_;
  rebuild_relationship_indexes();
  last_update_ = std::chrono::system_clock::now();
  refresh_grew();
  generation_.fetch_add(1, std::memory_order_release);
}

void ThreadSafeEntityCache::update_components(std::vector<Component> components) {
  std::unique_lock lock(mutex_);
  if (!reconcile(components_, component_index_, std::move(components))) {
    refresh_grew();
    return;
  }
  ++declaration_;
  rebuild_relationship_indexes();
  rebuild_operation_index();
  last_update_ = std::chrono::system_clock::now();
  refresh_grew();
  generation_.fetch_add(1, std::memory_order_release);
}

void ThreadSafeEntityCache::update_apps(std::vector<App> apps) {
  std::unique_lock lock(mutex_);
  if (!reconcile(apps_, app_index_, std::move(apps))) {
    refresh_grew();
    return;
  }
  ++declaration_;
  rebuild_relationship_indexes();
  rebuild_operation_index();
  last_update_ = std::chrono::system_clock::now();
  refresh_grew();
  generation_.fetch_add(1, std::memory_order_release);
}

void ThreadSafeEntityCache::update_functions(std::vector<Function> functions) {
  std::unique_lock lock(mutex_);
  if (!reconcile(functions_, function_index_, std::move(functions))) {
    refresh_grew();
    return;
  }
  ++declaration_;
  rebuild_relationship_indexes();
  last_update_ = std::chrono::system_clock::now();
  refresh_grew();
  generation_.fetch_add(1, std::memory_order_release);
}

void ThreadSafeEntityCache::update_topic_types(std::unordered_map<std::string, std::string> topic_types) {
  std::unique_lock lock(mutex_);
  if (patch_map(topic_type_cache_, std::move(topic_types))) {
    refresh_grew();
    generation_.fetch_add(1, std::memory_order_release);
  } else {
    refresh_grew();
  }
}

std::unordered_map<std::string, std::string> ThreadSafeEntityCache::get_node_to_app() const {
  std::shared_lock lock(mutex_);
  std::unordered_map<std::string, std::string> result;
  result.reserve(node_to_app_.size());
  node_to_app_.for_each([&](const std::string & fqn, const std::string & app_id) {
    result.emplace(fqn, app_id);
  });
  return result;
}

std::string ThreadSafeEntityCache::resolve_node_to_app(const std::string & node_fqn) const {
  std::shared_lock lock(mutex_);
  const std::string * app_id = node_to_app_.find(node_fqn);
  return app_id ? *app_id : "";
}

// ============================================================================
// Reader methods - List all
// ============================================================================

std::unique_ptr<const ThreadSafeEntityCache> ThreadSafeEntityCache::snapshot() const {
  std::vector<Area> areas;
  std::vector<Component> components;
  std::vector<App> apps;
  std::vector<Function> functions;
  std::unordered_map<std::string, std::string> node_to_app;
  std::unordered_map<std::string, std::string> topic_types;
  std::shared_ptr<const PeerIdIndex> peer_ids;
  PeerChanges data_changes;
  PeerChanges operation_changes;
  uint64_t generation;
  std::chrono::system_clock::time_point last_update;
  {
    std::shared_lock lock(mutex_);
    areas = areas_.collect_live();
    components = components_.collect_live();
    apps = apps_.collect_live();
    functions = functions_.collect_live();
    node_to_app.reserve(node_to_app_.size());
    node_to_app_.for_each([&](const std::string & fqn, const std::string & id) {
      node_to_app.emplace(fqn, id);
    });
    topic_types.reserve(topic_type_cache_.size());
    topic_type_cache_.for_each([&](const std::string & topic, const std::string & type) {
      topic_types.emplace(topic, type);
    });
    peer_ids = peer_id_index_;
    data_changes = data_changes_;
    operation_changes = operation_changes_;
    generation = generation_.load(std::memory_order_relaxed);
    last_update = last_update_;
  }

  // Build the copy's indexes after releasing the source lock. Reuse the
  // ordinary cache implementation rather than duplicating its aggregation
  // rules, or holding up discovery while a caller uses the snapshot.
  auto result = std::make_unique<ThreadSafeEntityCache>();
  result->update_all(std::move(areas), std::move(components), std::move(apps), std::move(functions),
                     std::move(node_to_app), std::move(peer_ids));
  result->update_topic_types(std::move(topic_types));
  result->data_changes_ = std::move(data_changes);
  result->operation_changes_ = std::move(operation_changes);
  result->generation_.store(generation, std::memory_order_relaxed);
  result->last_update_ = last_update;
  return result;
}

std::vector<Area> ThreadSafeEntityCache::get_areas() const {
  std::shared_lock lock(mutex_);
  return areas_.collect_live();
}

std::vector<Component> ThreadSafeEntityCache::get_components() const {
  std::shared_lock lock(mutex_);
  return components_.collect_live();
}

std::vector<App> ThreadSafeEntityCache::get_apps() const {
  std::shared_lock lock(mutex_);
  return apps_.collect_live();
}

std::vector<Function> ThreadSafeEntityCache::get_functions() const {
  std::shared_lock lock(mutex_);
  return functions_.collect_live();
}

std::string ThreadSafeEntityCache::get_topic_type(const std::string & topic_name) const {
  std::shared_lock lock(mutex_);
  const std::string * type = topic_type_cache_.find(topic_name);
  return type ? *type : "";
}

// ============================================================================
// Reader methods - Get by ID
// ============================================================================

std::optional<Area> ThreadSafeEntityCache::get_area(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = area_index_.find(id);
  if (slot && areas_.is_live(*slot)) {
    return areas_[*slot];
  }
  return std::nullopt;
}

std::optional<Component> ThreadSafeEntityCache::get_component(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = component_index_.find(id);
  if (slot && components_.is_live(*slot)) {
    return components_[*slot];
  }
  return std::nullopt;
}

std::optional<App> ThreadSafeEntityCache::get_app(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = app_index_.find(id);
  if (slot && apps_.is_live(*slot)) {
    return apps_[*slot];
  }
  return std::nullopt;
}

ThreadSafeEntityCache::MemberStatus ThreadSafeEntityCache::get_member_status(const MemberRef & member,
                                                                             const MemberRef & group,
                                                                             PeerCollection collection) const {
  std::shared_lock lock(mutex_);
  if (member.type == SovdEntityType::APP) {
    const auto * slot = app_index_.find(member.id);
    if (slot && apps_.is_live(*slot)) {
      const auto & app = apps_[*slot];
      MemberStatus status{app.source, app.available, app.declared_source.rfind("peer:", 0) == 0};
      if (group.type == SovdEntityType::AREA && app.source.rfind("peer:", 0) == 0) {
        const auto area = area_index_.find(group.id);
        status.in_peer_group = false;
        if (area && !app.peer_areas.empty()) {
          const auto id = peer_entity_id(areas_[*area], app.source.substr(5));
          status.in_peer_group =
              collection == PeerCollection::Operations
                  ? app.peer_areas.front() == id
                  : std::find(app.peer_areas.begin(), app.peer_areas.end(), id) != app.peer_areas.end();
        }
      } else if (group.type == SovdEntityType::FUNCTION && app.source.rfind("peer:", 0) == 0) {
        const auto function = function_index_.find(group.id);
        status.in_peer_group =
            function && app.peer_functions.count(peer_entity_id(functions_[*function], app.source.substr(5)));
      }
      return status;
    }
  } else if (member.type == SovdEntityType::COMPONENT) {
    const auto * slot = component_index_.find(member.id);
    if (slot && components_.is_live(*slot)) {
      const auto & component = components_[*slot];
      const auto source = component.routed_to.empty() ? component.source : "peer:" + component.routed_to;
      return {source, component.available, component.declared_source.rfind("peer:", 0) == 0};
    }
  }
  return {};
}

ThreadSafeEntityCache::AppLinksSnapshot ThreadSafeEntityCache::get_app_with_links(const std::string & id) const {
  AppLinksSnapshot snapshot;
  std::shared_lock lock(mutex_);

  const uint32_t * app_slot = app_index_.find(id);
  if (!app_slot || !apps_.is_live(*app_slot)) {
    return snapshot;
  }
  snapshot.app = apps_[*app_slot];

  const auto & component_id = snapshot.app->component_id;
  if (component_id.empty()) {
    return snapshot;
  }

  const uint32_t * comp_slot = component_index_.find(component_id);
  if (!comp_slot || !components_.is_live(*comp_slot)) {
    return snapshot;  // component referenced but missing - leave .component empty
  }
  snapshot.component = components_[*comp_slot];

  const auto & area_id = snapshot.component->area;
  if (area_id.empty()) {
    return snapshot;
  }

  const uint32_t * area_slot = area_index_.find(area_id);
  if (!area_slot || !areas_.is_live(*area_slot)) {
    return snapshot;  // area referenced but missing
  }
  snapshot.area = areas_[*area_slot];
  return snapshot;
}

ThreadSafeEntityCache::AppDependenciesSnapshot
ThreadSafeEntityCache::get_app_with_dependencies(const std::string & id) const {
  AppDependenciesSnapshot snapshot;
  std::shared_lock lock(mutex_);

  const uint32_t * app_slot = app_index_.find(id);
  if (!app_slot || !apps_.is_live(*app_slot)) {
    return snapshot;
  }
  snapshot.app = apps_[*app_slot];

  snapshot.dependencies.reserve(snapshot.app->depends_on.size());
  for (const auto & dep_id : snapshot.app->depends_on) {
    const uint32_t * dep_slot = app_index_.find(dep_id);
    if (dep_slot && apps_.is_live(*dep_slot)) {
      snapshot.dependencies.emplace_back(dep_id, apps_[*dep_slot]);
    } else {
      snapshot.dependencies.emplace_back(dep_id, std::nullopt);
    }
  }
  return snapshot;
}

std::optional<Function> ThreadSafeEntityCache::get_function(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = function_index_.find(id);
  if (slot && functions_.is_live(*slot)) {
    return functions_[*slot];
  }
  return std::nullopt;
}

// ============================================================================
// Reader methods - Check existence
// ============================================================================

bool ThreadSafeEntityCache::has_area(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = area_index_.find(id);
  return slot && areas_.is_live(*slot);
}

bool ThreadSafeEntityCache::has_component(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = component_index_.find(id);
  return slot && components_.is_live(*slot);
}

bool ThreadSafeEntityCache::has_app(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = app_index_.find(id);
  return slot && apps_.is_live(*slot);
}

bool ThreadSafeEntityCache::has_function(const std::string & id) const {
  std::shared_lock lock(mutex_);
  const uint32_t * slot = function_index_.find(id);
  return slot && functions_.is_live(*slot);
}

bool ThreadSafeEntityCache::has_entity(SovdEntityType type, const std::string & id) const {
  switch (type) {
    case SovdEntityType::AREA:
      return has_area(id);
    case SovdEntityType::COMPONENT:
      return has_component(id);
    case SovdEntityType::APP:
      return has_app(id);
    case SovdEntityType::FUNCTION:
      return has_function(id);
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return false;
  }
}

std::vector<SovdEntityType> ThreadSafeEntityCache::entity_types_of(const std::string & id) const {
  std::shared_lock lock(mutex_);
  std::vector<SovdEntityType> types;
  const uint32_t * slot = component_index_.find(id);
  if (slot && components_.is_live(*slot)) {
    types.push_back(SovdEntityType::COMPONENT);
  }
  slot = app_index_.find(id);
  if (slot && apps_.is_live(*slot)) {
    types.push_back(SovdEntityType::APP);
  }
  slot = area_index_.find(id);
  if (slot && areas_.is_live(*slot)) {
    types.push_back(SovdEntityType::AREA);
  }
  slot = function_index_.find(id);
  if (slot && functions_.is_live(*slot)) {
    types.push_back(SovdEntityType::FUNCTION);
  }
  return types;
}

// ============================================================================
// Relationship queries
// ============================================================================

std::vector<std::string> ThreadSafeEntityCache::get_apps_for_component(const std::string & component_id) const {
  std::shared_lock lock(mutex_);
  std::vector<std::string> result;

  const std::vector<uint32_t> * slots = component_to_apps_.find(component_id);
  if (slots) {
    result.reserve(slots->size());
    for (uint32_t slot : *slots) {
      if (apps_.is_live(slot)) {
        result.push_back(apps_[slot].id);
      }
    }
  }
  return result;
}

std::vector<std::string> ThreadSafeEntityCache::get_components_for_area(const std::string & area_id) const {
  std::shared_lock lock(mutex_);
  std::vector<std::string> result;

  const std::vector<uint32_t> * slots = area_to_components_.find(area_id);
  if (slots) {
    result.reserve(slots->size());
    for (uint32_t slot : *slots) {
      if (components_.is_live(slot)) {
        result.push_back(components_[slot].id);
      }
    }
  }
  return result;
}

std::vector<std::string> ThreadSafeEntityCache::get_apps_for_function(const std::string & function_id) const {
  std::shared_lock lock(mutex_);
  std::vector<std::string> result;

  const std::vector<uint32_t> * slots = function_to_apps_.find(function_id);
  if (slots) {
    result.reserve(slots->size());
    for (uint32_t slot : *slots) {
      if (apps_.is_live(slot)) {
        result.push_back(apps_[slot].id);
      }
    }
  }
  return result;
}

std::vector<std::string> ThreadSafeEntityCache::get_subareas(const std::string & area_id) const {
  std::shared_lock lock(mutex_);
  std::vector<std::string> result;

  const std::vector<uint32_t> * slots = area_to_subareas_.find(area_id);
  if (slots) {
    result.reserve(slots->size());
    for (uint32_t slot : *slots) {
      if (areas_.is_live(slot)) {
        result.push_back(areas_[slot].id);
      }
    }
  }
  return result;
}

// ============================================================================
// Aggregation methods
// ============================================================================

AggregatedOperations ThreadSafeEntityCache::get_app_operations(const std::string & app_id) const {
  std::shared_lock lock(mutex_);
  AggregatedOperations result;
  result.aggregation_level = "app";
  result.is_aggregated = false;

  const uint32_t * slot = app_index_.find(app_id);
  if (!slot || !apps_.is_live(*slot)) {
    return result;
  }

  const auto & app = apps_[*slot];
  result.services = app.services;
  result.actions = app.actions;
  if (!app.routed_to.empty()) {
    result.app_peers.emplace(app.id, app.routed_to);
  }
  if (!app.peer_operation_paths.empty()) {
    result.peer_operation_paths.emplace(MemberRef{}, app.peer_operation_paths);
  }
  result.source_ids.push_back(app_id);
  result.source_types.push_back(SovdEntityType::APP);

  return result;
}

std::vector<uint32_t> ThreadSafeEntityCache::routed_apps(const Component & component) const {
  std::vector<uint32_t> slots;
  if (const auto * hosted = component_to_apps_.find(component.id)) {
    const auto source = "peer:" + component.routed_to;
    for (const auto slot : *hosted) {
      if (apps_.is_live(slot) && apps_[slot].source == source) {
        slots.push_back(slot);
      }
    }
  }
  return slots;
}

AggregatedOperations ThreadSafeEntityCache::get_component_operations(const std::string & component_id) const {
  std::shared_lock lock(mutex_);
  AggregatedOperations result;
  if (const auto it = operation_changes_.find({SovdEntityType::COMPONENT, component_id});
      it != operation_changes_.end()) {
    result.peer_changes = combine_observations(it->second);
  }
  result.aggregation_level = "component";

  const uint32_t * comp_slot = component_index_.find(component_id);
  if (!comp_slot || !components_.is_live(*comp_slot)) {
    return result;
  }

  std::unordered_set<std::string> seen_service_paths;
  std::unordered_set<std::string> seen_action_paths;

  // A merged component keeps its local declarations for discovery, but
  // requests for a routed component go entirely to the serving peer.
  const auto & component = components_[*comp_slot];
  result.peer_filtered_operations = single_peer_parent(component) && component.peer_serves_operations == false;
  if (!component.routed_to.empty()) {
    if (component.source == "peer:" + component.routed_to) {
      collect_operations_from_component(*comp_slot, seen_service_paths, seen_action_paths, result);
    }
    const auto slots = routed_apps(component);
    collect_operations_from_apps(slots, seen_service_paths, seen_action_paths, result, true);
    result.is_aggregated = !slots.empty();
    return result;
  }
  // Add component's own operations first
  collect_operations_from_component(*comp_slot, seen_service_paths, seen_action_paths, result);

  // Add operations from hosted apps
  const std::vector<uint32_t> * app_slots = component_to_apps_.find(component_id);
  if (app_slots) {
    collect_operations_from_apps(*app_slots, seen_service_paths, seen_action_paths, result);
    // Mark as aggregated if we collected from apps
    if (!app_slots->empty()) {
      result.is_aggregated = true;
    }
  }

  return result;
}

AggregatedOperations ThreadSafeEntityCache::get_area_operations(const std::string & area_id) const {
  std::shared_lock lock(mutex_);
  AggregatedOperations result;
  if (const auto it = operation_changes_.find({SovdEntityType::AREA, area_id}); it != operation_changes_.end()) {
    result.peer_changes = combine_observations(it->second);
  }
  result.aggregation_level = "area";
  result.is_aggregated = true;  // Area operations are always aggregated

  const uint32_t * area_slot = area_index_.find(area_id);
  if (!area_slot || !areas_.is_live(*area_slot)) {
    return result;
  }

  std::unordered_set<std::string> seen_service_paths;
  std::unordered_set<std::string> seen_action_paths;

  // Get all components in this area
  const std::vector<uint32_t> * comp_slots = area_to_components_.find(area_id);
  if (comp_slots) {
    for (uint32_t comp_slot : *comp_slots) {
      if (!components_.is_live(comp_slot)) {
        continue;
      }

      const auto & comp = components_[comp_slot];

      // A local declaration of a routed component does not describe the
      // serving peer's operations. Keep the member addressable, and take
      // its inventory from the peer's Apps and live area response.
      if (!comp.routed_to.empty() && comp.source != "peer:" + comp.routed_to) {
        result.source_ids.push_back(comp.id);
        result.source_types.push_back(SovdEntityType::COMPONENT);
      } else {
        collect_operations_from_component(comp_slot, seen_service_paths, seen_action_paths, result);
      }
      if (!comp.routed_to.empty()) {
        result.area_component_peers.emplace(comp.id, comp.routed_to);
        if (comp.peer_serves_operations != false) {
          result.possible_component_peers.insert(comp.routed_to);
        }
      }

      // Areas group the Apps themselves. A local App's operations still
      // run here even if its hosting Component's own requests go to a peer.
      const std::vector<uint32_t> * app_slots = component_to_apps_.find(comp.id);
      if (app_slots) {
        collect_operations_from_apps(*app_slots, seen_service_paths, seen_action_paths, result);
      }
    }
  }

  result.peer_filtered_operations = !result.area_component_peers.empty() && result.possible_component_peers.empty();
  return result;
}

AggregatedOperations ThreadSafeEntityCache::get_function_operations(const std::string & function_id) const {
  std::shared_lock lock(mutex_);
  AggregatedOperations result;
  if (const auto it = operation_changes_.find({SovdEntityType::FUNCTION, function_id});
      it != operation_changes_.end()) {
    result.peer_changes = combine_observations(it->second);
  }
  result.aggregation_level = "function";
  result.is_aggregated = true;  // Function operations are always aggregated

  const uint32_t * func_slot = function_index_.find(function_id);
  if (!func_slot || !functions_.is_live(*func_slot)) {
    return result;
  }

  std::unordered_set<std::string> seen_service_paths;
  std::unordered_set<std::string> seen_action_paths;

  // Get all apps implementing this function
  const std::vector<uint32_t> * app_slots = function_to_apps_.find(function_id);
  if (app_slots) {
    collect_operations_from_apps(*app_slots, seen_service_paths, seen_action_paths, result);
  }

  return result;
}

// ============================================================================
// Configuration aggregation methods
// ============================================================================

AggregatedConfigurations ThreadSafeEntityCache::get_entity_configurations(SovdEntityType type,
                                                                          const std::string & entity_id) const {
  switch (type) {
    case SovdEntityType::APP:
      return get_app_configurations(entity_id);
    case SovdEntityType::COMPONENT:
      return get_component_configurations(entity_id);
    case SovdEntityType::AREA:
      return get_area_configurations(entity_id);
    case SovdEntityType::FUNCTION:
      return get_function_configurations(entity_id);
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return {};
  }
}

AggregatedConfigurations ThreadSafeEntityCache::get_app_configurations(const std::string & app_id) const {
  std::shared_lock lock(mutex_);
  AggregatedConfigurations result;
  result.aggregation_level = "app";
  result.is_aggregated = false;

  const uint32_t * slot = app_index_.find(app_id);
  if (!slot || !apps_.is_live(*slot)) {
    return result;
  }

  const auto & app = apps_[*slot];

  // App must have a resolvable FQN to have parameters
  auto eff_fqn = app.effective_fqn();
  if (!eff_fqn.empty()) {
    NodeConfigInfo info;
    info.node_fqn = std::move(eff_fqn);
    info.app_id = app_id;
    info.entity_id = app_id;
    result.nodes.push_back(info);
  }

  result.source_ids.push_back(app_id);
  return result;
}

AggregatedConfigurations ThreadSafeEntityCache::get_component_configurations(const std::string & component_id) const {
  std::shared_lock lock(mutex_);
  AggregatedConfigurations result;
  result.aggregation_level = "component";

  const uint32_t * comp_slot = component_index_.find(component_id);
  if (!comp_slot || !components_.is_live(*comp_slot)) {
    return result;
  }

  result.source_ids.push_back(component_id);

  // Collect node FQNs from hosted apps
  const std::vector<uint32_t> * app_slots = component_to_apps_.find(component_id);
  if (app_slots) {
    for (uint32_t app_slot : *app_slots) {
      if (!apps_.is_live(app_slot)) {
        continue;
      }
      const auto & app = apps_[app_slot];
      auto eff_fqn = app.effective_fqn();
      if (!eff_fqn.empty()) {
        NodeConfigInfo info;
        info.node_fqn = std::move(eff_fqn);
        info.app_id = app.id;
        info.entity_id = component_id;
        result.nodes.push_back(info);
        result.source_ids.push_back(app.id);
      }
    }
    // Only mark as aggregated if there are multiple nodes (sources)
    // A component with a single app should behave like a non-aggregated entity
    result.is_aggregated = result.nodes.size() > 1;
  }

  return result;
}

AggregatedConfigurations ThreadSafeEntityCache::get_area_configurations(const std::string & area_id) const {
  std::shared_lock lock(mutex_);
  AggregatedConfigurations result;
  result.aggregation_level = "area";

  const uint32_t * area_slot = area_index_.find(area_id);
  if (!area_slot || !areas_.is_live(*area_slot)) {
    return result;
  }

  result.source_ids.push_back(area_id);

  // Get all components in this area
  const std::vector<uint32_t> * comp_slots = area_to_components_.find(area_id);
  if (comp_slots) {
    for (uint32_t comp_slot : *comp_slots) {
      if (!components_.is_live(comp_slot)) {
        continue;
      }

      const auto & comp = components_[comp_slot];
      result.source_ids.push_back(comp.id);

      // Add node FQNs from component's apps
      const std::vector<uint32_t> * app_slots = component_to_apps_.find(comp.id);
      if (app_slots) {
        for (uint32_t app_slot : *app_slots) {
          if (!apps_.is_live(app_slot)) {
            continue;
          }
          const auto & app = apps_[app_slot];
          auto eff_fqn = app.effective_fqn();
          if (!eff_fqn.empty()) {
            NodeConfigInfo info;
            info.node_fqn = std::move(eff_fqn);
            info.app_id = app.id;
            info.entity_id = area_id;
            result.nodes.push_back(info);
            result.source_ids.push_back(app.id);
          }
        }
      }
    }
  }

  // Only mark as aggregated if there are multiple nodes
  result.is_aggregated = result.nodes.size() > 1;

  return result;
}

AggregatedConfigurations ThreadSafeEntityCache::get_function_configurations(const std::string & function_id) const {
  std::shared_lock lock(mutex_);
  AggregatedConfigurations result;
  result.aggregation_level = "function";

  const uint32_t * func_slot = function_index_.find(function_id);
  if (!func_slot || !functions_.is_live(*func_slot)) {
    return result;
  }

  result.source_ids.push_back(function_id);

  // Get all apps implementing this function
  const std::vector<uint32_t> * app_slots = function_to_apps_.find(function_id);
  if (app_slots) {
    for (uint32_t app_slot : *app_slots) {
      if (!apps_.is_live(app_slot)) {
        continue;
      }
      const auto & app = apps_[app_slot];
      auto eff_fqn = app.effective_fqn();
      if (!eff_fqn.empty()) {
        NodeConfigInfo info;
        info.node_fqn = std::move(eff_fqn);
        info.app_id = app.id;
        info.entity_id = function_id;
        result.nodes.push_back(info);
        result.source_ids.push_back(app.id);
      }
    }
  }

  // Only mark as aggregated if there are multiple nodes
  result.is_aggregated = result.nodes.size() > 1;

  return result;
}

// ============================================================================
// Operation lookup
// ============================================================================

std::optional<EntityRef> ThreadSafeEntityCache::find_operation_owner(const std::string & operation_path) const {
  std::shared_lock lock(mutex_);
  const EntityRef * ref = operation_index_.find(operation_path);
  if (ref) {
    return *ref;
  }
  return std::nullopt;
}

// ============================================================================
// Diagnostics
// ============================================================================

EntityCacheStats ThreadSafeEntityCache::get_stats() const {
  std::shared_lock lock(mutex_);
  EntityCacheStats stats;
  stats.area_count = areas_.live_count();
  stats.component_count = components_.live_count();
  stats.app_count = apps_.live_count();
  stats.function_count = functions_.live_count();
  stats.total_operations = operation_index_.size();
  stats.capacity = capacity_;
  // refresh_grew() folds each container's transient grew() flag into grew_ and
  // clears the containers, so the cached member is the source of truth here.
  // Re-querying the containers would always read false post-refresh.
  stats.grew = grew_;
  stats.generation = generation_.load(std::memory_order_acquire);
  stats.overflow_count = overflow_count_;
  stats.last_update = last_update_;
  return stats;
}

std::string ThreadSafeEntityCache::validate() const {
  std::shared_lock lock(mutex_);
  std::ostringstream errors;

  auto check_index = [&errors](const char * what, const auto & index, const auto & store) {
    index.for_each([&](const std::string & id, uint32_t slot) {
      if (slot >= store.slot_count()) {
        errors << what << " index out of bounds: " << id << " -> " << slot << "\n";
      } else if (!store.is_live(slot)) {
        errors << what << " index points to dead slot: " << id << " -> " << slot << "\n";
      } else if (store[static_cast<size_t>(slot)].id != id) {
        errors << what << " index mismatch: " << id << " -> " << store[static_cast<size_t>(slot)].id << "\n";
      }
    });
  };

  check_index("Area", area_index_, areas_);
  check_index("Component", component_index_, components_);
  check_index("App", app_index_, apps_);
  check_index("Function", function_index_, functions_);

  // Live-count consistency: each live slot must be reachable via its index.
  auto check_live_consistency = [&errors](const char * what, const auto & store, const auto & index) {
    size_t reachable = 0;
    store.for_each_live([&](uint32_t slot, const auto & entity) {
      const uint32_t * mapped = index.find(entity.id);
      if (mapped && *mapped == slot) {
        ++reachable;
      } else {
        errors << what << " live slot not reachable via index: " << entity.id << " (slot " << slot << ")\n";
      }
    });
    if (reachable != store.live_count()) {
      errors << what << " live-count inconsistency: reachable=" << reachable << " live_count=" << store.live_count()
             << "\n";
    }
  };

  check_live_consistency("Area", areas_, area_index_);
  check_live_consistency("Component", components_, component_index_);
  check_live_consistency("App", apps_, app_index_);
  check_live_consistency("Function", functions_, function_index_);

  // Check for duplicate IDs across all live entities
  std::unordered_set<std::string> seen_ids;
  areas_.for_each_live([&](uint32_t, const Area & area) {
    if (!seen_ids.insert(area.id).second) {
      errors << "Duplicate area ID: " << area.id << "\n";
    }
  });
  components_.for_each_live([&](uint32_t, const Component & comp) {
    if (!seen_ids.insert(comp.id).second) {
      errors << "Duplicate component ID (or conflicts with area): " << comp.id << "\n";
    }
  });
  apps_.for_each_live([&](uint32_t, const App & app) {
    if (!seen_ids.insert(app.id).second) {
      errors << "Duplicate app ID (or conflicts with other entity): " << app.id << "\n";
    }
  });
  functions_.for_each_live([&](uint32_t, const Function & func) {
    if (!seen_ids.insert(func.id).second) {
      errors << "Duplicate function ID (or conflicts with other entity): " << func.id << "\n";
    }
  });

  return errors.str();
}

std::chrono::system_clock::time_point ThreadSafeEntityCache::get_last_update() const {
  std::shared_lock lock(mutex_);
  return last_update_;
}

uint64_t ThreadSafeEntityCache::generation() const {
  return generation_.load(std::memory_order_acquire);
}

// ============================================================================
// Index rebuild helpers
// ============================================================================
//
// Primary id->slot indexes are maintained incrementally inside reconcile().
// Only the derived relationship and operation indexes are rebuilt from scratch
// after a change, since they are pure functions of the (now-updated) stores.

void ThreadSafeEntityCache::rebuild_relationship_indexes() {
  component_to_apps_.reset();
  component_to_subcomponents_.reset();
  area_to_components_.reset();
  area_to_subareas_.reset();
  function_to_apps_.reset();
  function_to_components_.reset();

  // Build component_to_apps from apps' component_id
  apps_.for_each_live([&](uint32_t slot, const App & app) {
    if (!app.component_id.empty()) {
      component_to_apps_.get_or_create(app.component_id).push_back(slot);
    }
  });

  // Build area_to_components from components' area
  components_.for_each_live([&](uint32_t slot, const Component & comp) {
    if (!comp.area.empty()) {
      area_to_components_.get_or_create(comp.area).push_back(slot);
    }
  });

  // Build component_to_subcomponents from components' parent_component_id.
  //
  // Nothing indexed this direction before, so a hierarchical parent Component
  // could not have its children enumerated from the cache at all: the only
  // child lookups were linear scans in the discovery layer. Member resolution
  // needs it, because a parent Component is a grouping whose resources come
  // from its children.
  components_.for_each_live([&](uint32_t slot, const Component & comp) {
    if (!comp.parent_component_id.empty()) {
      component_to_subcomponents_.get_or_create(comp.parent_component_id).push_back(slot);
    }
  });

  // Build area_to_subareas from areas' parent_area_id
  areas_.for_each_live([&](uint32_t slot, const Area & area) {
    if (!area.parent_area_id.empty()) {
      area_to_subareas_.get_or_create(area.parent_area_id).push_back(slot);
    }
  });

  // Build function_to_apps and function_to_components from Function::hosts.
  //
  // `hosts` may name either an App or a Component. Only the App half was
  // indexed, and a host id that resolved to a Component was dropped without a
  // word, so a Function hosting a Component reported none of that Component's
  // resources. Both halves are indexed now; a host id that resolves to neither
  // is still skipped, because there is nothing to point at.
  //
  // Each host is indexed once per Function. A Function listing one App twice
  // hosts it once, and every collection over the Function's members walks this
  // index: a host kept 200,000 times made each one scan that App's operations
  // 200,000 times under the shared lock. The other indexes need no such guard:
  // each is built from a single-valued field (an App's component, a
  // Component's area or parent, an Area's parent), and reconcile keeps one
  // slot per ID, so a slot is pushed at most once.
  std::unordered_set<std::string> hosts_seen;
  functions_.for_each_live([&](uint32_t, const Function & func) {
    hosts_seen.clear();
    for (const auto & host_id : func.hosts) {
      if (!hosts_seen.insert(host_id).second) {
        continue;
      }
      const uint32_t * app_slot = app_index_.find(host_id);
      if (app_slot && apps_.is_live(*app_slot)) {
        function_to_apps_.get_or_create(func.id).push_back(*app_slot);
        continue;
      }
      const uint32_t * comp_slot = component_index_.find(host_id);
      if (comp_slot && components_.is_live(*comp_slot)) {
        function_to_components_.get_or_create(func.id).push_back(*comp_slot);
      }
    }
  });
}

std::vector<MemberRef> ThreadSafeEntityCache::get_members(SovdEntityType type, const std::string & entity_id) const {
  std::shared_lock lock(mutex_);
  std::vector<MemberRef> members;
  std::unordered_set<std::string> seen;

  // One traversal for every grouping kind. Before this there were several, and
  // they disagreed: Area operations did not descend into subareas, Function
  // walks dropped Component hosts, and a parent Component had no walk at all.
  // A caller that resolves an item to a member and a caller that lists the
  // grouping's items have to agree, or the aggregator advertises what it will
  // not serve.
  //
  // `seen` is not defensive bookkeeping. Component-parent cycles are known to
  // occur - the aggregation classifier handles them explicitly - and the
  // manifest validator only checks that a parent exists, not that the graph is
  // acyclic. Keyed by type and id: an App sharing its Component's id is a
  // member of its own, not a repeat of the Component.
  const auto key = [](SovdEntityType member_type, const std::string & id) {
    return to_string(member_type) + ":" + id;
  };
  const auto add = [&](SovdEntityType member_type, const std::string & id) {
    if (!id.empty() && seen.insert(key(member_type, id)).second) {
      members.push_back(MemberRef{member_type, id});
    }
  };

  // Declared before the recursive lambdas that call each other.
  std::function<void(const std::string &)> collect_component;
  std::function<void(const std::string &)> collect_area;

  collect_component = [&](const std::string & component_id) {
    add(SovdEntityType::COMPONENT, component_id);
    if (const std::vector<uint32_t> * app_slots = component_to_apps_.find(component_id)) {
      for (uint32_t slot : *app_slots) {
        if (apps_.is_live(slot)) {
          add(SovdEntityType::APP, apps_[slot].id);
        }
      }
    }
    if (const std::vector<uint32_t> * child_slots = component_to_subcomponents_.find(component_id)) {
      for (uint32_t slot : *child_slots) {
        if (components_.is_live(slot) && !seen.count(key(SovdEntityType::COMPONENT, components_[slot].id))) {
          collect_component(components_[slot].id);
        }
      }
    }
  };

  collect_area = [&](const std::string & area_id) {
    if (const std::vector<uint32_t> * comp_slots = area_to_components_.find(area_id)) {
      for (uint32_t slot : *comp_slots) {
        if (components_.is_live(slot)) {
          collect_component(components_[slot].id);
        }
      }
    }
    if (const std::vector<uint32_t> * sub_slots = area_to_subareas_.find(area_id)) {
      for (uint32_t slot : *sub_slots) {
        if (areas_.is_live(slot) && seen.insert(key(SovdEntityType::AREA, areas_[slot].id)).second) {
          collect_area(areas_[slot].id);
        }
      }
    }
  };

  switch (type) {
    case SovdEntityType::AREA:
      seen.insert(key(SovdEntityType::AREA, entity_id));
      collect_area(entity_id);
      break;
    case SovdEntityType::COMPONENT:
      // The Component itself is a member: unlike an Area or a Function it can
      // own services and actions of its own, and the operations aggregation
      // already counts those before its Apps.
      collect_component(entity_id);
      break;
    case SovdEntityType::FUNCTION:
      if (const std::vector<uint32_t> * app_slots = function_to_apps_.find(entity_id)) {
        for (uint32_t slot : *app_slots) {
          if (apps_.is_live(slot)) {
            add(SovdEntityType::APP, apps_[slot].id);
          }
        }
      }
      if (const std::vector<uint32_t> * comp_slots = function_to_components_.find(entity_id)) {
        for (uint32_t slot : *comp_slots) {
          if (components_.is_live(slot)) {
            collect_component(components_[slot].id);
          }
        }
      }
      break;
    case SovdEntityType::APP:
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
      // A leaf is its own only member, so a caller that resolves an item
      // against one needs no traversal and no special case of its own. Listed
      // rather than defaulted because the build treats an unhandled enumerator
      // as an error, which is what makes a new entity type surface here.
      add(type, entity_id);
      break;
  }

  return members;
}

void ThreadSafeEntityCache::rebuild_operation_index() {
  operation_index_.reset();

  // Index operations from components
  components_.for_each_live([&](uint32_t slot, const Component & comp) {
    for (const auto & svc : comp.services) {
      operation_index_.insert_or_assign(svc.full_path, EntityRef{SovdEntityType::COMPONENT, slot});
    }
    for (const auto & act : comp.actions) {
      operation_index_.insert_or_assign(act.full_path, EntityRef{SovdEntityType::COMPONENT, slot});
    }
  });

  // Index operations from apps (apps take priority over components for same path)
  apps_.for_each_live([&](uint32_t slot, const App & app) {
    for (const auto & svc : app.services) {
      operation_index_.insert_or_assign(svc.full_path, EntityRef{SovdEntityType::APP, slot});
    }
    for (const auto & act : app.actions) {
      operation_index_.insert_or_assign(act.full_path, EntityRef{SovdEntityType::APP, slot});
    }
  });
}

// ============================================================================
// Aggregation helpers
// ============================================================================

void ThreadSafeEntityCache::collect_operations_from_apps(const std::vector<uint32_t> & app_slots,
                                                         std::unordered_set<std::string> & seen_service_paths,
                                                         std::unordered_set<std::string> & seen_action_paths,
                                                         AggregatedOperations & result, bool use_peer_ids) const {
  for (uint32_t slot : app_slots) {
    if (!apps_.is_live(slot)) {
      continue;
    }
    const auto & app = apps_[slot];
    // A wholly forwarded operation keeps the member ID used by the owner.
    // Only the aggregator's own collections use collision-renamed IDs.
    const auto & id = use_peer_ids && !app.original_id.empty() ? app.original_id : app.id;
    if (!app.routed_to.empty()) {
      result.app_peers.emplace(id, app.routed_to);
    }
    if (!app.peer_operation_paths.empty()) {
      result.peer_operation_paths.emplace(MemberRef{SovdEntityType::APP, id}, app.peer_operation_paths);
    }
    result.source_ids.push_back(id);
    result.source_types.push_back(SovdEntityType::APP);

    // A path another member already listed for the same kind is listed once,
    // and the App is one more owner of it: on another gateway's graph it is
    // another operation.
    for (const auto & svc : app.services) {
      if (seen_service_paths.insert(svc.full_path).second) {
        result.services.push_back(svc);
      }
      result.add_typed_owner(OperationKind::SERVICE, svc.full_path, MemberRef{SovdEntityType::APP, id}, svc.type);
    }
    for (const auto & act : app.actions) {
      if (seen_action_paths.insert(act.full_path).second) {
        result.actions.push_back(act);
      }
      result.add_typed_owner(OperationKind::ACTION, act.full_path, MemberRef{SovdEntityType::APP, id}, act.type);
    }
  }
}

void ThreadSafeEntityCache::collect_operations_from_component(uint32_t comp_slot,
                                                              std::unordered_set<std::string> & seen_service_paths,
                                                              std::unordered_set<std::string> & seen_action_paths,
                                                              AggregatedOperations & result) const {
  if (!components_.is_live(comp_slot)) {
    return;
  }

  const auto & comp = components_[comp_slot];
  result.source_ids.push_back(comp.id);
  result.source_types.push_back(SovdEntityType::COMPONENT);

  for (const auto & svc : comp.services) {
    if (seen_service_paths.insert(svc.full_path).second) {
      result.services.push_back(svc);
    }
    result.add_typed_owner(OperationKind::SERVICE, svc.full_path, MemberRef{SovdEntityType::COMPONENT, comp.id},
                           svc.type);
  }
  for (const auto & act : comp.actions) {
    if (seen_action_paths.insert(act.full_path).second) {
      result.actions.push_back(act);
    }
    result.add_typed_owner(OperationKind::ACTION, act.full_path, MemberRef{SovdEntityType::COMPONENT, comp.id},
                           act.type);
  }
}

// ============================================================================
// Data aggregation methods
// ============================================================================

AggregatedData ThreadSafeEntityCache::get_entity_data(SovdEntityType type, const std::string & entity_id) const {
  // Each get_*_data method takes its own lock
  switch (type) {
    case SovdEntityType::APP:
      return get_app_data(entity_id);
    case SovdEntityType::COMPONENT:
      return get_component_data(entity_id);
    case SovdEntityType::AREA:
      return get_area_data(entity_id);
    case SovdEntityType::FUNCTION:
      return get_function_data(entity_id);
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return {};
  }
}

AggregatedData ThreadSafeEntityCache::get_app_data(const std::string & app_id) const {
  std::shared_lock lock(mutex_);

  const uint32_t * slot = app_index_.find(app_id);
  if (!slot || !apps_.is_live(*slot)) {
    return {};
  }

  AggregatedData result;
  result.aggregation_level = "app";
  result.is_aggregated = false;

  std::unordered_set<std::string> seen_topics;
  collect_topics_from_app(*slot, seen_topics, result);

  return result;
}

AggregatedData ThreadSafeEntityCache::get_component_data(const std::string & component_id) const {
  std::shared_lock lock(mutex_);

  const uint32_t * comp_slot = component_index_.find(component_id);
  if (!comp_slot || !components_.is_live(*comp_slot)) {
    return {};
  }

  AggregatedData result;
  if (const auto it = data_changes_.find({SovdEntityType::COMPONENT, component_id}); it != data_changes_.end()) {
    result.peer_changes = combine_observations(it->second);
  }
  result.aggregation_level = "component";

  std::unordered_set<std::string> seen_topics;

  const auto & component = components_[*comp_slot];
  result.peer_filtered_data = single_peer_parent(component) && component.peer_serves_data == false;
  if (!component.routed_to.empty()) {
    if (component.source == "peer:" + component.routed_to) {
      collect_topics_from_component(*comp_slot, seen_topics, result);
    }
    const auto slots = routed_apps(component);
    collect_topics_from_apps(slots, seen_topics, result);
    result.is_aggregated = !slots.empty();
    return result;
  }
  // Collect from component itself
  collect_topics_from_component(*comp_slot, seen_topics, result);

  // Collect from hosted apps
  const std::vector<uint32_t> * app_slots = component_to_apps_.find(component_id);
  if (app_slots) {
    collect_topics_from_apps(*app_slots, seen_topics, result);
    result.is_aggregated = !app_slots->empty();
  }

  return result;
}

AggregatedData ThreadSafeEntityCache::get_area_data(const std::string & area_id) const {
  std::shared_lock lock(mutex_);
  auto result = area_declaration_locked(area_id);
  if (result.is_aggregated) {
    if (const auto it = data_changes_.find({SovdEntityType::AREA, area_id}); it != data_changes_.end()) {
      result.peer_changes = combine_observations(it->second);
    }
  }
  return result;
}

AggregatedData ThreadSafeEntityCache::area_declaration_locked(const std::string & area_id) const {
  const uint32_t * area_slot = area_index_.find(area_id);
  if (!area_slot || !areas_.is_live(*area_slot)) {
    return {};
  }

  AggregatedData result;
  result.aggregation_level = "area";
  result.is_aggregated = true;
  result.source_ids.push_back(area_id);
  result.source_types.push_back(SovdEntityType::AREA);

  std::unordered_set<std::string> seen_topics;

  // Collect from all components in this area **and its subareas** (recursive)
  std::vector<uint32_t> component_slots;
  std::unordered_set<std::string> visited_areas;
  std::vector<std::string> pending_areas;
  pending_areas.push_back(area_id);

  while (!pending_areas.empty()) {
    const std::string current_area = pending_areas.back();
    pending_areas.pop_back();

    // Skip already-visited areas to prevent infinite loops in case of cycles
    if (!visited_areas.insert(current_area).second) {
      continue;
    }

    // Collect components directly associated with this area
    const std::vector<uint32_t> * comp_slots = area_to_components_.find(current_area);
    if (comp_slots) {
      component_slots.insert(component_slots.end(), comp_slots->begin(), comp_slots->end());
    }

    // Traverse into subareas
    const std::vector<uint32_t> * subarea_slots = area_to_subareas_.find(current_area);
    if (subarea_slots) {
      for (uint32_t subarea_slot : *subarea_slots) {
        if (areas_.is_live(subarea_slot)) {
          pending_areas.push_back(areas_[subarea_slot].id);
        }
      }
    }
  }

  bool has_peer = false;
  for (uint32_t comp_slot : component_slots) {
    if (components_.is_live(comp_slot)) {
      const auto & component = components_[comp_slot];
      // A local declaration of a routed component supplies no topics to
      // this graph. Otherwise it would take precedence over a peer App
      // on the same topic and redirect a bare PUT to a local subscriber.
      if (component.routed_to.empty() || component.source == "peer:" + component.routed_to) {
        collect_topics_from_component(comp_slot, seen_topics, result);
      } else {
        result.source_ids.push_back(component.id);
        result.source_types.push_back(SovdEntityType::COMPONENT);
      }
      if (!component.routed_to.empty()) {
        has_peer = true;
        if (component.peer_serves_data != false) {
          result.possible_component_peers.insert(component.routed_to);
        }
      }
      // App IDs take precedence when parsing a qualified data ID.
      const auto app_slot = app_index_.find(component.id);
      const bool app_in_this_area =
          app_slot && std::any_of(component_slots.begin(), component_slots.end(), [&](uint32_t slot) {
            return components_[slot].id == apps_[*app_slot].component_id;
          });
      if (!app_in_this_area) {
        if (!component.routed_to.empty()) {
          result.area_component_peers.emplace(component.id, component.routed_to);
        } else if (component.source.rfind("peer:", 0) != 0) {
          for (const auto & topic : component.topics.publishes) {
            result.area_component_topics[topic].push_back(component.id);
            result.record_member_direction(component.id, topic, "publish");
          }
          for (const auto & topic : component.topics.subscribes) {
            result.record_member_direction(component.id, topic, "subscribe");
            auto & members = result.area_component_topics[topic];
            if (std::find(members.begin(), members.end(), component.id) == members.end()) {
              members.push_back(component.id);
            }
          }
        }
      }
      const std::vector<uint32_t> * app_slots = component_to_apps_.find(components_[comp_slot].id);
      if (app_slots) {
        collect_topics_from_apps(*app_slots, seen_topics, result);
      }
    }
  }

  result.peer_filtered_data = has_peer && result.possible_component_peers.empty();
  return result;
}

AggregatedData ThreadSafeEntityCache::get_function_data(const std::string & function_id) const {
  std::shared_lock lock(mutex_);

  const uint32_t * func_slot = function_index_.find(function_id);
  if (!func_slot || !functions_.is_live(*func_slot)) {
    return {};
  }

  AggregatedData result;
  if (const auto it = data_changes_.find({SovdEntityType::FUNCTION, function_id}); it != data_changes_.end()) {
    result.peer_changes = combine_observations(it->second);
  }
  result.aggregation_level = "function";
  result.is_aggregated = true;
  result.source_ids.push_back(function_id);
  result.source_types.push_back(SovdEntityType::FUNCTION);

  std::unordered_set<std::string> seen_topics;

  // Collect from all apps implementing this function
  const std::vector<uint32_t> * app_slots = function_to_apps_.find(function_id);
  if (app_slots) {
    collect_topics_from_apps(*app_slots, seen_topics, result);
  }

  return result;
}

// ============================================================================
// Data aggregation helpers
// ============================================================================

void ThreadSafeEntityCache::collect_topics_from_app(uint32_t app_slot, std::unordered_set<std::string> & seen_topics,
                                                    AggregatedData & result) const {
  if (!apps_.is_live(app_slot)) {
    return;
  }

  const auto & app = apps_[app_slot];
  result.source_ids.push_back(app.id);
  result.source_types.push_back(SovdEntityType::APP);

  // Record this app against every topic it touches, whichever side it is on.
  // A topic seen from both sides stays one item, so its owner list is what
  // tells a caller that addressing it names more than one member.
  const bool peer = app.source.rfind("peer:", 0) == 0;
  if (peer) {
    result.peer_sources.emplace(app.id, app.source);
    if (app.declared_source.rfind("peer:", 0) == 0) {
      result.forwarded_sources.emplace(app.id, app.declared_source);
    }
  }
  const auto attribute = [&result, &app, peer](const std::string & topic, const char * direction) {
    result.record_member_direction(app.id, topic, direction);
    if (!peer) {
      result.record_local_direction(topic, direction);
    }
    auto & owners = result.owners_by_topic[topic];
    if (std::find(owners.begin(), owners.end(), app.id) == owners.end()) {
      owners.push_back(app.id);
    }
  };

  // Publishers
  for (const auto & topic : app.topics.publishes) {
    attribute(topic, "publish");
    auto [_, inserted] = seen_topics.insert(topic);
    if (inserted) {
      result.topics.push_back({topic, "", "publish"});
    } else {
      // Topic already seen as subscriber - update direction to "both"
      for (auto & t : result.topics) {
        if (t.name == topic && t.direction == "subscribe") {
          t.direction = "both";
          break;
        }
      }
    }
  }

  // Subscribers
  for (const auto & topic : app.topics.subscribes) {
    attribute(topic, "subscribe");
    auto [_, inserted] = seen_topics.insert(topic);
    if (inserted) {
      result.topics.push_back({topic, "", "subscribe"});
    } else {
      // Topic already seen - might be both pub and sub, update direction
      for (auto & t : result.topics) {
        if (t.name == topic && t.direction == "publish") {
          t.direction = "both";
          break;
        }
      }
    }
  }
}

void ThreadSafeEntityCache::collect_topics_from_apps(const std::vector<uint32_t> & app_slots,
                                                     std::unordered_set<std::string> & seen_topics,
                                                     AggregatedData & result) const {
  for (uint32_t slot : app_slots) {
    collect_topics_from_app(slot, seen_topics, result);
  }
}

void ThreadSafeEntityCache::collect_topics_from_component(uint32_t comp_slot,
                                                          std::unordered_set<std::string> & seen_topics,
                                                          AggregatedData & result) const {
  if (!components_.is_live(comp_slot)) {
    return;
  }

  const auto & comp = components_[comp_slot];
  result.source_ids.push_back(comp.id);
  result.source_types.push_back(SovdEntityType::COMPONENT);

  // Publishers
  for (const auto & topic : comp.topics.publishes) {
    if (comp.source.rfind("peer:", 0) != 0) {
      result.record_local_direction(topic, "publish");
    }
    auto [_, inserted] = seen_topics.insert(topic);
    if (inserted) {
      result.topics.push_back({topic, "", "publish"});
    } else {
      // Topic already seen as subscriber - update direction to "both"
      for (auto & t : result.topics) {
        if (t.name == topic && t.direction == "subscribe") {
          t.direction = "both";
          break;
        }
      }
    }
  }

  // Subscribers
  for (const auto & topic : comp.topics.subscribes) {
    if (comp.source.rfind("peer:", 0) != 0) {
      result.record_local_direction(topic, "subscribe");
    }
    auto [_, inserted] = seen_topics.insert(topic);
    if (inserted) {
      result.topics.push_back({topic, "", "subscribe"});
    } else {
      // Topic already seen - might be both pub and sub, update direction
      for (auto & t : result.topics) {
        if (t.name == topic && t.direction == "publish") {
          t.direction = "both";
          break;
        }
      }
    }
  }
}

}  // namespace ros2_medkit_gateway
