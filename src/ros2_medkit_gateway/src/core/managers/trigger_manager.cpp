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

#include "ros2_medkit_gateway/core/managers/trigger_manager.hpp"

#include <algorithm>
#include <cstddef>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <utility>

#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/managers/log_manager.hpp"

namespace ros2_medkit_gateway {

namespace {
/// The item name of a data resource path: "/speed" is "speed".
std::string data_item_name(const std::string & resource_path) {
  return (!resource_path.empty() && resource_path.front() == '/') ? resource_path.substr(1) : resource_path;
}

/// The entity type a trigger's `entity_type` ("apps", "components", "areas",
/// "functions") names, UNKNOWN for anything else.
SovdEntityType trigger_entity_type(const std::string & entity_type) {
  if (entity_type == "apps") {
    return SovdEntityType::APP;
  }
  if (entity_type == "components") {
    return SovdEntityType::COMPONENT;
  }
  if (entity_type == "areas") {
    return SovdEntityType::AREA;
  }
  if (entity_type == "functions") {
    return SovdEntityType::FUNCTION;
  }
  return SovdEntityType::UNKNOWN;
}
}  // namespace

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

TriggerManager::TriggerManager(ResourceChangeNotifier & notifier, ConditionRegistry & conditions, TriggerStore & store,
                               const TriggerConfig & config,
                               std::shared_ptr<TopicSubscriptionTransport> topic_transport,
                               std::shared_ptr<DataItemSource> data_source)
  : notifier_(notifier)
  , conditions_(conditions)
  , store_(store)
  , config_(config)
  , topic_transport_(std::move(topic_transport))
  , data_source_(std::move(data_source)) {
  // Subscribe to all resource changes (empty filter = catch-all)
  NotifierFilter filter;
  notifier_sub_id_ = notifier_.subscribe(filter, [this](const ResourceChange & change) {
    on_resource_change(change);
  });
}

TriggerManager::~TriggerManager() {
  shutdown();
}

void TriggerManager::shutdown() {
  if (shutdown_flag_.exchange(true)) {
    return;  // Already shut down
  }

  notifier_.unsubscribe(notifier_sub_id_);

  std::lock_guard<std::mutex> lock(triggers_mutex_);
  for (auto & [id, state] : triggers_) {
    state->active.store(false);
    state->cv.notify_all();
  }
  // Drop every per-trigger subscription handle so the underlying transport
  // tears down its rclcpp resources before the manager goes away.
  topic_handles_.clear();
}

// ---------------------------------------------------------------------------
// ID generation
// ---------------------------------------------------------------------------

std::string TriggerManager::generate_id() {
  uint64_t id = next_id_.fetch_add(1);
  return "trig_" + std::to_string(id);
}

// ---------------------------------------------------------------------------
// Dispatch index helpers
// ---------------------------------------------------------------------------

std::string TriggerManager::dispatch_key(const std::string & collection, const std::string & entity_id) {
  return collection + ":" + entity_id;
}

void TriggerManager::add_to_dispatch_index(const std::string & trigger_id, const std::string & collection,
                                           const std::string & entity_id) {
  // Exact match key
  dispatch_index_[dispatch_key(collection, entity_id)].insert(trigger_id);
  // Catch-all key (for hierarchy triggers)
  dispatch_index_[dispatch_key(collection, "")].insert(trigger_id);
}

void TriggerManager::remove_from_dispatch_index(const std::string & trigger_id, const std::string & collection,
                                                const std::string & entity_id) {
  auto remove_from = [&](const std::string & key) {
    auto it = dispatch_index_.find(key);
    if (it != dispatch_index_.end()) {
      it->second.erase(trigger_id);
      if (it->second.empty()) {
        dispatch_index_.erase(it);
      }
    }
  };
  remove_from(dispatch_key(collection, entity_id));
  remove_from(dispatch_key(collection, ""));
}

// ---------------------------------------------------------------------------
// Hierarchy matching
// ---------------------------------------------------------------------------

void TriggerManager::set_entity_children_fn(EntityChildrenFn fn) {
  std::lock_guard<std::mutex> lock(hierarchy_mutex_);
  entity_children_fn_ = std::move(fn);
}

void TriggerManager::set_collection_scope_fn(const std::string & collection, CollectionScopeFn fn) {
  std::lock_guard<std::mutex> lock(hierarchy_mutex_);
  collection_scope_fns_[collection] = std::move(fn);
}

void TriggerManager::set_restore_replay_fn(const std::string & collection, RestoreReplayFn fn) {
  std::lock_guard<std::mutex> lock(hierarchy_mutex_);
  restore_replay_fns_[collection] = std::move(fn);
}

void TriggerManager::set_log_manager(LogManager * log_manager) {
  log_manager_ = log_manager;
}

void TriggerManager::set_resolve_topic_fn(ResolveTopicFn fn) {
  std::lock_guard<std::mutex> lock(triggers_mutex_);
  resolve_topic_fn_ = std::move(fn);
}

void TriggerManager::set_warn_log_fn(WarnLogFn fn) {
  std::lock_guard<std::mutex> lock(triggers_mutex_);
  warn_log_fn_ = std::move(fn);
}

void TriggerManager::set_unresolved_timeout(std::chrono::seconds timeout) {
  std::lock_guard<std::mutex> lock(triggers_mutex_);
  unresolved_timeout_ = timeout;
}

void TriggerManager::retry_unresolved_triggers() {
  if (shutdown_flag_.load()) {
    return;
  }

  // Collected under the lock, emitted after release: warn_log_fn_ is an
  // arbitrary external callback and must not run under triggers_mutex_.
  std::vector<std::string> warnings;
  WarnLogFn warn_fn;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);

    if (unresolved_data_triggers_.empty() || !resolve_topic_fn_ || !topic_transport_) {
      return;
    }

    auto now = std::chrono::steady_clock::now();
    std::vector<size_t> resolved_indices;
    std::vector<size_t> expired_indices;
    std::vector<size_t> stale_indices;

    for (size_t i = 0; i < unresolved_data_triggers_.size(); ++i) {
      auto & entry = unresolved_data_triggers_[i];

      auto trigger_it = triggers_.find(entry.trigger_id);
      if (trigger_it == triggers_.end()) {
        // The trigger was deleted or expired while its topic was still
        // unresolved. Subscribing for it now would install a handle under a
        // trigger id nothing owns, and nothing would ever release it.
        stale_indices.push_back(i);
        continue;
      }

      // The give-up budget starts when discovery first reports the entity. An
      // entity this gateway has never seen is not a resolution failure, and the
      // orphan sweep leaves the record alone for exactly the same reason - the
      // attempt and the record therefore end together, never one before the
      // other.
      if (!entry.entity_seen_at.has_value() && trigger_it->second->entity_seen.load()) {
        entry.entity_seen_at = now;
      }

      if (entry.entity_seen_at.has_value()) {
        if (now - *entry.entity_seen_at > unresolved_timeout_) {
          // Give up loudly: the trigger stays registered and ACTIVE, but with no
          // subscription it will never fire. Silence here is a dead alarm the
          // operator believes in.
          expired_indices.push_back(i);
          warnings.push_back("trigger '" + entry.trigger_id + "': gave up resolving resource_path '" +
                             entry.resource_path + "' to a topic for entity '" + entry.entity_id + "' after " +
                             std::to_string(unresolved_timeout_.count()) +
                             " s of the entity being discovered. The trigger stays active but cannot fire; delete it "
                             "and recreate it once the topic exists.");
          continue;
        }
      } else if (!entry.waiting_reported && now - entry.created_at > unresolved_timeout_) {
        // Waiting on an undiscovered entity is unbounded on purpose, so it is
        // announced once. Without this the trigger is indistinguishable from
        // one that resolved.
        entry.waiting_reported = true;
        warnings.push_back("trigger '" + entry.trigger_id + "': entity '" + entry.entity_id +
                           "' has not appeared in discovery after " + std::to_string(unresolved_timeout_.count()) +
                           " s, so resource_path '" + entry.resource_path +
                           "' cannot be resolved to a topic. The trigger stays active and keeps retrying, and it "
                           "cannot fire until that entity is discovered.");
      }

      std::string topic_name = resolve_topic_fn_(entry.entity_id, entry.entity_type, entry.resource_path);
      if (!topic_name.empty()) {
        // Update the trigger's resolved_topic_name + register a transport
        // handle whose lifetime is tied to the trigger entry (cleared on
        // remove()/cleanup_expired_trigger()).
        {
          std::lock_guard<std::mutex> state_lock(trigger_it->second->mtx);
          trigger_it->second->info.resolved_topic_name = topic_name;
        }
        const std::string trigger_id = entry.trigger_id;
        const std::string entity_id = entry.entity_id;
        const SovdEntityType entity_type = trigger_entity_type(entry.entity_type);
        const std::string resource_path = entry.resource_path;
        auto handle = topic_transport_->subscribe(
            topic_name, /*msg_type=*/"", [this, entity_type, entity_id, resource_path](const nlohmann::json & sample) {
              notifier_.notify("data", entity_type, entity_id, resource_path, sample, ChangeType::UPDATED);
            });
        if (handle) {
          topic_handles_[trigger_id] = std::move(handle);
          resolved_indices.push_back(i);
        } else {
          // Subscribe failed (rclcpp threw inside TriggerTopicSubscriber).
          // Keep the trigger on the pending list so the next retry tick can
          // try again; the subscriber has already logged the root cause.
          // Without this guard the trigger would be marked resolved but
          // never deliver samples.
          // Index intentionally NOT added to resolved_indices.
        }
      }
    }

    // Remove resolved, expired and stale entries (reverse order to maintain indices)
    std::vector<size_t> to_remove;
    to_remove.insert(to_remove.end(), resolved_indices.begin(), resolved_indices.end());
    to_remove.insert(to_remove.end(), expired_indices.begin(), expired_indices.end());
    to_remove.insert(to_remove.end(), stale_indices.begin(), stale_indices.end());
    std::sort(to_remove.rbegin(), to_remove.rend());
    for (size_t idx : to_remove) {
      unresolved_data_triggers_.erase(unresolved_data_triggers_.begin() + static_cast<std::ptrdiff_t>(idx));
    }
    warn_fn = warn_log_fn_;
  }

  if (warn_fn) {
    for (const auto & w : warnings) {
      warn_fn(w);
    }
  }
}

void TriggerManager::set_entity_exists_fn(EntityExistsFn fn) {
  std::lock_guard<std::mutex> lock(entity_exists_mutex_);
  entity_exists_fn_ = std::move(fn);
}

bool TriggerManager::entity_exists(const TriggerState & state) const {
  std::lock_guard<std::mutex> lock(entity_exists_mutex_);
  return entity_exists_fn_ && entity_exists_fn_(state.info.entity_id, state.info.entity_type);
}

void TriggerManager::sweep_orphaned_triggers() {
  // Phase 1: collect orphaned triggers under lock
  std::vector<std::pair<std::string, std::string>> orphaned;  // trigger id, entity id
  std::vector<std::pair<std::string, std::shared_ptr<TriggerState>>> to_replay;
  WarnLogFn warn_fn;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    std::lock_guard<std::mutex> elock(entity_exists_mutex_);
    if (!entity_exists_fn_) {
      return;
    }
    warn_fn = warn_log_fn_;
    for (const auto & [id, state] : triggers_) {
      // entity_id and entity_type are immutable after creation - safe to read without state->mtx
      if (!state->active.load()) {
        continue;
      }
      if (entity_exists_fn_(state->info.entity_id, state->info.entity_type)) {
        state->entity_seen.store(true);
        if (state->replay_pending.load()) {
          to_replay.emplace_back(id, state);
        }
        continue;
      }
      // An entity this gateway has never seen has not disappeared from its
      // discovery, so a trigger on it is not orphaned - the sweep runs from
      // the first tick after startup, long before DDS has reported nodes that
      // were already running when the gateway came up. Sweeping it there would
      // delete a restored persistent trigger from the shared store, and
      // restore runs once per process, so nothing would ever bring it back.
      if (!state->entity_seen.load()) {
        continue;
      }
      orphaned.emplace_back(id, state->info.entity_id);
    }
  }

  // Phase 2: remove without holding triggers_mutex_ (remove() re-acquires it)
  for (const auto & entry : orphaned) {
    remove(entry.first);
  }

  // A sweep deletes a persistent trigger from the store as well, so the
  // operator loses it permanently. Name what went and why.
  if (warn_fn) {
    for (const auto & entry : orphaned) {
      warn_fn("orphan sweep: removed trigger '" + entry.first + "' because entity '" + entry.second +
              "' is not in the discovery cache.");
    }
  }

  // Phase 3: restored triggers whose entity is now discovered replay what it
  // lists, unless a live change already made them do so.
  for (const auto & [id, state] : to_replay) {
    if (shutdown_flag_.load()) {
      return;
    }
    const ReplayFetch fetch = fetch_restore_replay(*state);
    ReplayOutcome outcome;
    bool ended = false;
    {
      std::lock_guard<std::mutex> lock(state->mtx);
      if (state->info.status != TriggerStatus::ACTIVE || !state->active.load()) {
        continue;
      }
      ended = replay_restored_locked(*state, fetch, outcome);
      state->cv.notify_all();
    }
    finish_restore_replay(outcome);
    if (ended) {
      remove(id);
    }
  }
}

bool TriggerManager::matches_entity(const TriggerState & state, const ResourceChange & change) const {
  {
    std::lock_guard<std::mutex> lock(hierarchy_mutex_);
    auto scope_it = collection_scope_fns_.find(change.collection);
    if (scope_it != collection_scope_fns_.end() && scope_it->second) {
      return scope_it->second(state.info.entity_type, state.info.entity_id, change.value);
    }
  }

  // An id names an entity within its type only: an Area and a Function may
  // share one, and by id alone a change of the Area fired the Function's
  // triggers. A change of several entities that share the id lists their
  // types, and is one change: a trigger it matches directly and through the
  // hierarchy fires once. A change that names no type (an update's status, by
  // its update id) is matched by its id.
  const bool untyped = change.entity_type == SovdEntityType::UNKNOWN && change.entity_types.empty();
  const auto is_of = [&change](SovdEntityType type) {
    return change.entity_type == type ||
           std::find(change.entity_types.begin(), change.entity_types.end(), type) != change.entity_types.end();
  };

  // Direct match
  if ((untyped || is_of(trigger_entity_type(state.info.entity_type))) && state.info.entity_id == change.entity_id) {
    return true;
  }

  // Hierarchy match: check if the changed entity is a descendant. The
  // descendants are the Apps under the trigger's entity.
  if (!untyped && !is_of(SovdEntityType::APP)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(hierarchy_mutex_);
  if (!entity_children_fn_) {
    return false;
  }

  auto children = entity_children_fn_(state.info.entity_id, state.info.entity_type);
  return std::find(children.begin(), children.end(), change.entity_id) != children.end();
}

// ---------------------------------------------------------------------------
// Expiry check
// ---------------------------------------------------------------------------

bool TriggerManager::is_expired(const TriggerState & state) const {
  if (!state.info.expires_at.has_value()) {
    return false;
  }
  return std::chrono::system_clock::now() >= state.info.expires_at.value();
}

// ---------------------------------------------------------------------------
// ISO 8601 formatting
// ---------------------------------------------------------------------------

std::string TriggerManager::to_iso8601(const std::chrono::system_clock::time_point & tp) {
  auto time_t_val = std::chrono::system_clock::to_time_t(tp);
  std::tm tm_val{};
  gmtime_r(&time_t_val, &tm_val);

  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch()).count() % 1000;

  std::ostringstream oss;
  oss << std::put_time(&tm_val, "%Y-%m-%dT%H:%M:%S") << "." << std::setw(3) << std::setfill('0') << ms << "Z";
  return oss.str();
}

// ---------------------------------------------------------------------------
// CRUD
// ---------------------------------------------------------------------------

tl::expected<TriggerInfo, TriggerCreateError> TriggerManager::create(const TriggerCreateRequest & req) {
  // Validate condition type
  auto evaluator = conditions_.get(req.condition_type);
  if (!evaluator) {
    return tl::make_unexpected(
        TriggerCreateError{TriggerError::ValidationError, "Unknown condition type: " + req.condition_type});
  }

  // Validate condition params
  auto validation = evaluator->validate_params(req.condition_params);
  if (!validation.has_value()) {
    return tl::make_unexpected(TriggerCreateError{TriggerError::ValidationError, validation.error()});
  }

  auto now = std::chrono::system_clock::now();

  // Build TriggerInfo outside the lock - generate_id() uses atomic next_id_
  auto state = std::make_shared<TriggerState>();
  state->info.id = generate_id();
  state->info.entity_id = req.entity_id;
  state->info.entity_type = req.entity_type;
  state->info.resource_uri = req.resource_uri;
  state->info.collection = req.collection;
  state->info.resource_path = req.resource_path;
  state->info.resolved_topic_name = req.resolved_topic_name;
  state->info.path = req.path;
  state->info.condition_type = req.condition_type;
  state->info.condition_params = req.condition_params;
  state->info.protocol = req.protocol;
  state->info.multishot = req.multishot;
  state->info.persistent = req.persistent;
  state->info.lifetime_sec = req.lifetime_sec;
  state->info.log_settings = req.log_settings;
  state->info.status = TriggerStatus::ACTIVE;
  state->info.created_at = now;

  if (req.lifetime_sec.has_value()) {
    state->info.expires_at = now + std::chrono::seconds(req.lifetime_sec.value());
  }

  // Persist before inserting into memory - if persistence fails, nothing is in-memory
  if (req.persistent) {
    auto save_result = store_.save(state->info);
    if (!save_result.has_value()) {
      return tl::make_unexpected(
          TriggerCreateError{TriggerError::PersistenceError, "Failed to persist trigger: " + save_result.error()});
    }
  }

  auto info_copy = state->info;

  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);

    // Check capacity under the lock
    if (triggers_.size() >= static_cast<size_t>(config_.max_triggers)) {
      // Clean up persisted record if we just saved one
      if (req.persistent) {
        (void)store_.remove(state->info.id);
      }
      return tl::make_unexpected(
          TriggerCreateError{TriggerError::CapacityExceeded,
                             "Maximum trigger capacity (" + std::to_string(config_.max_triggers) + ") reached"});
    }

    add_to_dispatch_index(state->info.id, state->info.collection, state->info.entity_id);
    triggers_[state->info.id] = std::move(state);
  }

  // Subscribe data triggers. A known topic goes to the transport. Without one, the item source reads the item, or, with
  // no item source, deferred resolution waits for the topic (retry_unresolved_triggers() picks it up).
  if (req.collection == "data") {
    const std::string entity_id = req.entity_id;
    const SovdEntityType entity_type = trigger_entity_type(req.entity_type);
    const std::string resource_path = req.resource_path;
    const auto notify_sample = [this, entity_type, entity_id, resource_path](const nlohmann::json & sample) {
      notifier_.notify("data", entity_type, entity_id, resource_path, sample, ChangeType::UPDATED);
    };
    // A failed subscribe rolls the trigger back, so the caller does not get a 201 for a trigger that will never
    // deliver. A persisted record goes too, so a restart does not bring a doomed trigger back.
    const auto roll_back = [&](const std::string & what) -> tl::expected<TriggerInfo, TriggerCreateError> {
      {
        std::lock_guard<std::mutex> lock(triggers_mutex_);
        remove_from_dispatch_index(info_copy.id, info_copy.collection, info_copy.entity_id);
        triggers_.erase(info_copy.id);
      }
      if (req.persistent) {
        (void)store_.remove(info_copy.id);
      }
      return tl::make_unexpected(TriggerCreateError{TriggerError::SubscribeFailed, what});
    };
    if (topic_transport_ && !req.resolved_topic_name.empty()) {
      auto handle = topic_transport_->subscribe(req.resolved_topic_name, /*msg_type=*/"", notify_sample);
      if (!handle) {
        return roll_back("Failed to subscribe to topic '" + req.resolved_topic_name +
                         "' for data trigger; see gateway log for the rclcpp root cause");
      }
      std::lock_guard<std::mutex> lock(triggers_mutex_);
      topic_handles_[info_copy.id] = std::move(handle);
    } else if (data_source_ && !req.resource_path.empty()) {
      auto handle = data_source_->watch(entity_type, req.entity_id, data_item_name(req.resource_path), notify_sample);
      if (!handle) {
        return roll_back("Failed to watch data item '" + req.resource_path + "' of entity '" + req.entity_id + "'");
      }
      std::lock_guard<std::mutex> lock(triggers_mutex_);
      topic_handles_[info_copy.id] = std::move(handle);
    } else if (topic_transport_ && !req.resource_path.empty()) {
      std::lock_guard<std::mutex> lock(triggers_mutex_);
      // The entity was validated to exist before this request was accepted, so
      // it counts as seen and the give-up budget runs from now.
      const auto queued_at = std::chrono::steady_clock::now();
      unresolved_data_triggers_.push_back({info_copy.id, req.entity_id, req.entity_type, req.resource_path, queued_at,
                                           queued_at, /*waiting_reported=*/false});
    }
  }

  return info_copy;
}

std::optional<TriggerInfo> TriggerManager::get(const std::string & trigger_id) {
  std::shared_ptr<TriggerState> state;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    auto it = triggers_.find(trigger_id);
    if (it == triggers_.end()) {
      return std::nullopt;
    }
    state = it->second;
  }
  std::lock_guard<std::mutex> sub_lock(state->mtx);
  return state->info;
}

std::vector<TriggerInfo> TriggerManager::list(const std::string & entity_type, const std::string & entity_id) {
  std::lock_guard<std::mutex> lock(triggers_mutex_);
  std::vector<TriggerInfo> result;
  for (const auto & [id, state] : triggers_) {
    std::lock_guard<std::mutex> sub_lock(state->mtx);
    if (state->info.entity_type == entity_type && state->info.entity_id == entity_id) {
      result.push_back(state->info);
    }
  }
  return result;
}

tl::expected<TriggerInfo, TriggerCreateError> TriggerManager::update(const std::string & trigger_id, int new_lifetime) {
  if (new_lifetime <= 0) {
    return tl::make_unexpected(TriggerCreateError{TriggerError::ValidationError,
                                                  "Lifetime must be positive, got: " + std::to_string(new_lifetime)});
  }

  std::shared_ptr<TriggerState> state;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    auto it = triggers_.find(trigger_id);
    if (it == triggers_.end()) {
      return tl::make_unexpected(TriggerCreateError{TriggerError::NotFound, "Trigger not found: " + trigger_id});
    }
    state = it->second;
  }

  std::lock_guard<std::mutex> sub_lock(state->mtx);

  state->info.lifetime_sec = new_lifetime;
  state->info.expires_at = std::chrono::system_clock::now() + std::chrono::seconds(new_lifetime);

  // Persist if needed
  if (state->info.persistent) {
    nlohmann::json fields;
    fields["lifetime_sec"] = new_lifetime;
    fields["expires_at"] = to_iso8601(state->info.expires_at.value());
    (void)store_.update(trigger_id, fields);
  }

  return state->info;
}

bool TriggerManager::remove(const std::string & trigger_id) {
  std::shared_ptr<TriggerState> state;
  std::string collection;
  std::string entity_id;
  bool persistent = false;
  OnRemovedCallback on_removed_copy;
  // Capture the per-trigger transport handle here so its destructor
  // (which unsubscribes from the underlying topic) runs after we drop
  // triggers_mutex_, keeping the lock window short.
  std::unique_ptr<TopicSubscriptionHandle> released_handle;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    auto it = triggers_.find(trigger_id);
    if (it == triggers_.end()) {
      return false;
    }
    state = it->second;
    {
      std::lock_guard<std::mutex> sub_lock(state->mtx);
      collection = state->info.collection;
      entity_id = state->info.entity_id;
      persistent = state->info.persistent;
    }
    remove_from_dispatch_index(trigger_id, collection, entity_id);
    triggers_.erase(it);
    auto h_it = topic_handles_.find(trigger_id);
    if (h_it != topic_handles_.end()) {
      released_handle = std::move(h_it->second);
      topic_handles_.erase(h_it);
    }
    on_removed_copy = on_removed_;  // Copy under lock to avoid data race
  }

  // Mark inactive and wake any waiting SSE stream
  state->active.store(false);
  state->cv.notify_all();

  // released_handle goes out of scope here, unsubscribing the topic for
  // data triggers (no-op for non-data triggers, which never registered one).

  // Remove from persistent store if applicable (outside triggers_mutex_)
  if (persistent) {
    (void)store_.remove(trigger_id);
  }

  if (on_removed_copy) {
    on_removed_copy(trigger_id);
  }

  return true;
}

// ---------------------------------------------------------------------------
// SSE synchronization
// ---------------------------------------------------------------------------

std::shared_ptr<TriggerManager::TriggerState> TriggerManager::find_state(const std::string & trigger_id) const {
  std::lock_guard<std::mutex> lock(triggers_mutex_);
  auto it = triggers_.find(trigger_id);
  return it == triggers_.end() ? nullptr : it->second;
}

bool TriggerManager::wait_for_stream_event(const std::string & trigger_id, uint64_t cursor,
                                           std::chrono::milliseconds timeout) {
  auto state = find_state(trigger_id);
  if (!state) {
    return true;  // Already removed - signal caller to stop
  }
  std::unique_lock<std::mutex> sub_lock(state->mtx);
  return state->cv.wait_for(sub_lock, timeout, [&]() {
    return state->newest_stream_id != cursor || !state->active.load() || shutdown_flag_.load();
  });
}

bool TriggerManager::wait_for_event(const std::string & trigger_id, std::chrono::milliseconds timeout) {
  auto state = find_state(trigger_id);
  if (!state) {
    return true;  // Already removed - signal caller to stop
  }
  std::unique_lock<std::mutex> sub_lock(state->mtx);
  return state->cv.wait_for(sub_lock, timeout, [&]() {
    return state->newest_stream_id != state->reader_cursor || !state->active.load() || shutdown_flag_.load();
  });
}

void TriggerManager::cleanup_expired_trigger(const std::string & trigger_id,
                                             const std::shared_ptr<TriggerState> & state) {
  // Guard: only one thread may clean up a given trigger (I7 fix).
  // Both is_active() (SSE handler) and on_resource_change() (notifier worker) can
  // call this concurrently. The atomic exchange ensures exactly one proceeds.
  if (!state->active.exchange(false)) {
    return;  // Another thread already cleaned up
  }

  // Caller must NOT hold triggers_mutex_ or state->mtx.
  // Mark terminated under state lock, then clean up under triggers lock.
  bool persistent = false;
  std::string collection;
  std::string entity_id;
  {
    std::lock_guard<std::mutex> sub_lock(state->mtx);
    state->info.status = TriggerStatus::TERMINATED;
    persistent = state->info.persistent;
    collection = state->info.collection;
    entity_id = state->info.entity_id;
  }
  state->cv.notify_all();

  // Persist status change (outside all locks)
  if (persistent) {
    nlohmann::json fields;
    fields["status"] = "TERMINATED";
    (void)store_.update(trigger_id, fields);
  }

  // Remove from dispatch index, triggers map, and topic-handle map; the
  // released handle's dtor unsubscribes the underlying topic. The unique_ptr
  // is moved out from under the lock so the unsubscribe runs without holding
  // triggers_mutex_, mirroring the remove() ordering.
  OnRemovedCallback on_removed_copy;
  std::unique_ptr<TopicSubscriptionHandle> released_handle;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    remove_from_dispatch_index(trigger_id, collection, entity_id);
    triggers_.erase(trigger_id);
    auto h_it = topic_handles_.find(trigger_id);
    if (h_it != topic_handles_.end()) {
      released_handle = std::move(h_it->second);
      topic_handles_.erase(h_it);
    }
    on_removed_copy = on_removed_;
  }

  // released_handle drops here -> transport unsubscribe.

  // Fire on_removed callback (I8 fix) - consistent with remove()
  if (on_removed_copy) {
    on_removed_copy(trigger_id);
  }
}

bool TriggerManager::is_active(const std::string & trigger_id) {
  std::shared_ptr<TriggerState> state;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    auto it = triggers_.find(trigger_id);
    if (it == triggers_.end()) {
      return false;
    }
    state = it->second;
  }

  {
    std::lock_guard<std::mutex> sub_lock(state->mtx);

    if (!state->active.load()) {
      return false;
    }

    if (state->info.status == TriggerStatus::TERMINATED) {
      return false;
    }

    if (!is_expired(*state)) {
      return true;
    }
  }

  // Expired: clean up fully (releases state->mtx first, then re-acquires locks as needed)
  cleanup_expired_trigger(trigger_id, state);
  return false;
}

std::optional<TriggerManager::StreamRead> TriggerManager::read_stream_events(const std::string & trigger_id,
                                                                             uint64_t cursor) {
  auto state = find_state(trigger_id);
  if (!state) {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> sub_lock(state->mtx);
  StreamRead read;
  // Ids are consecutive: the cursor is unread events below the newest.
  const uint64_t unread = state->newest_stream_id - cursor;
  const uint64_t held = std::min<uint64_t>(unread, state->events.size());
  read.lost = unread - held;
  for (auto it = state->events.end() - static_cast<std::ptrdiff_t>(held); it != state->events.end(); ++it) {
    read.events.push_back(*it);
  }
  return read;
}

std::optional<TriggerManager::StreamCursorRange> TriggerManager::stream_cursor_range(const std::string & trigger_id) {
  auto state = find_state(trigger_id);
  if (!state) {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> sub_lock(state->mtx);
  const uint64_t lowest = state->newest_stream_id - state->events.size();
  return StreamCursorRange{state->first_stream_cursor, lowest, state->newest_stream_id, state->delivered_stream_id};
}

std::optional<TriggerManager::StreamStart>
TriggerManager::open_stream(const std::string & trigger_id, const std::optional<std::string> & last_event_id) {
  auto range = stream_cursor_range(trigger_id);
  if (!range) {
    return std::nullopt;
  }
  // No clamp to `lowest`: read_stream_events counts the events after the
  // cursor that the log dropped and reports them as lost.
  if (!last_event_id) {
    return StreamStart{range->delivered, false};
  }
  const uint64_t resume_at = parse_last_event_id(*last_event_id);
  if (resume_at < range->first || resume_at > range->newest) {
    return StreamStart{range->newest, true};
  }
  return StreamStart{resume_at, false};
}

void TriggerManager::mark_delivered(const std::string & trigger_id, uint64_t id) {
  auto state = find_state(trigger_id);
  if (!state) {
    return;
  }
  std::lock_guard<std::mutex> sub_lock(state->mtx);
  state->delivered_stream_id = std::max(state->delivered_stream_id, id);
}

std::optional<uint64_t> TriggerManager::newest_stream_id(const std::string & trigger_id) {
  auto range = stream_cursor_range(trigger_id);
  if (!range) {
    return std::nullopt;
  }
  return range->newest;
}

std::optional<nlohmann::json> TriggerManager::consume_pending_event(const std::string & trigger_id) {
  auto state = find_state(trigger_id);
  if (!state) {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> sub_lock(state->mtx);
  const uint64_t unread = state->newest_stream_id - state->reader_cursor;
  if (unread == 0) {
    return std::nullopt;
  }
  // The oldest unread event the log still holds.
  const uint64_t held = std::min<uint64_t>(unread, state->events.size());
  const auto & event = state->events[state->events.size() - held];
  state->reader_cursor = event.id;
  return std::optional<nlohmann::json>(std::in_place, event.frame);
}

nlohmann::json TriggerManager::events_lost_frame(const std::string & message) {
  nlohmann::json frame;
  frame["timestamp"] = to_iso8601(std::chrono::system_clock::now());
  frame["error"] = {{"error_code", ERR_VENDOR_ERROR}, {"vendor_code", ERR_X_MEDKIT_EVENTS_LOST}, {"message", message}};
  return frame;
}

// ---------------------------------------------------------------------------
// Callbacks
// ---------------------------------------------------------------------------

void TriggerManager::set_on_removed(OnRemovedCallback callback) {
  std::lock_guard<std::mutex> lock(triggers_mutex_);
  on_removed_ = std::move(callback);
}

// ---------------------------------------------------------------------------
// Persistent trigger loading
// ---------------------------------------------------------------------------

size_t TriggerManager::load_persistent_triggers() {
  if (config_.on_restart_behavior != "restore") {
    return 0;
  }

  // Collected under the lock, emitted after release: warn_log_fn_ is an
  // arbitrary external callback and must not run under triggers_mutex_.
  std::vector<std::string> warnings;
  WarnLogFn warn_fn;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    warn_fn = warn_log_fn_;
  }

  auto load_result = store_.load_all();
  if (!load_result.has_value()) {
    // Restore runs once, during construction. A store that cannot be read
    // therefore does not delay the operator's persistent triggers, it ends
    // them: the REST API answers 404 for the life of the process, exactly as
    // if they had never been created.
    if (warn_fn) {
      warn_fn("persistent trigger restore: reading the trigger store failed (" + load_result.error() +
              "). No persistent trigger was restored, and restore is not retried, so they stay absent until this "
              "gateway is restarted.");
    }
    return 0;
  }

  // Oldest first, so that when the rows outnumber max_triggers the triggers
  // restored are the ones created first. The store returns rows in no set order.
  auto & rows = load_result.value();
  std::stable_sort(rows.begin(), rows.end(), [](const TriggerInfo & a, const TriggerInfo & b) {
    return a.created_at < b.created_at;
  });

  size_t restored = 0;
  size_t over_limit = 0;
  std::string over_limit_ids;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);
    for (auto & info : rows) {
      // Every row in the store holds its id, restored or not: one skipped below
      // (not supported here, terminated, expired) is still in the store, and
      // SqliteTriggerStore::save replaces a row with the same id. So next_id_
      // goes past each loaded id before any row is skipped. IDs are "trig_N".
      if (const auto underscore_pos = info.id.find('_'); underscore_pos != std::string::npos) {
        try {
          const auto loaded_id = std::stoull(info.id.substr(underscore_pos + 1));
          uint64_t current = next_id_.load();
          while (current <= loaded_id && !next_id_.compare_exchange_weak(current, loaded_id + 1)) {
          }
        } catch (...) {
          // Non-numeric suffix - skip ID adjustment
        }
      }

      // A TERMINATED row is a trigger that already ran its course; the store
      // keeps it as a record, and not restoring it is what TERMINATED means.
      if (info.status != TriggerStatus::ACTIVE) {
        continue;
      }

      if (config_.off_collections.count(info.collection) > 0) {
        // The resource is not served. The row stays ACTIVE in the store, unlike
        // an expired one, so the trigger comes back once it is served again.
        warnings.push_back("persistent trigger restore: trigger '" + info.id + "' on entity '" + info.entity_id +
                           "' watches '" + info.collection +
                           "', which is not supported on this gateway; it is not restored and stays in the store.");
        continue;
      }

      if (info.expires_at.has_value() && std::chrono::system_clock::now() >= info.expires_at.value()) {
        // The operator created this one and it is not coming back. Say so once
        // - the write-back below makes it TERMINATED, so the next restart
        // takes the branch above instead.
        warnings.push_back("persistent trigger restore: trigger '" + info.id + "' on entity '" + info.entity_id +
                           "' expired while the gateway was down and was not restored.");
        nlohmann::json fields;
        fields["status"] = "TERMINATED";
        auto update_result = store_.update(info.id, fields);
        if (!update_result.has_value()) {
          warnings.push_back("persistent trigger restore: marking expired trigger '" + info.id +
                             "' TERMINATED in the store failed (" + update_result.error() +
                             "). It stays ACTIVE on disk and is re-examined on every restart.");
        }
        continue;
      }

      // create() refuses a trigger past max_triggers; restore keeps the same
      // limit. A row can be over it when it was skipped above on an earlier
      // run (resource not served) while new triggers filled the limit. The row
      // stays ACTIVE in the store, like one on a resource not served, so it is
      // restored on a later start once there is room.
      if (triggers_.size() >= static_cast<size_t>(config_.max_triggers)) {
        if (over_limit < 10) {
          over_limit_ids += (over_limit == 0 ? "'" : ", '") + info.id + "'";
        }
        ++over_limit;
        continue;
      }

      auto state = std::make_shared<TriggerState>();
      state->info = std::move(info);
      // This process has never discovered the entity, so the orphan sweep must
      // not read "missing from the cache" as "gone" until discovery has had
      // its say.
      state->entity_seen.store(false);
      {
        std::lock_guard<std::mutex> replay_lock(hierarchy_mutex_);
        state->replay_pending.store(restore_replay_fns_.count(state->info.collection) > 0);
      }

      // Restore previous value state if available
      auto state_result = store_.load_state(state->info.id);
      if (state_result.has_value() && state_result.value().has_value()) {
        state->previous_value = state_result.value().value();
        state->has_previous_value = true;
      }

      add_to_dispatch_index(state->info.id, state->info.collection, state->info.entity_id);

      const std::string trigger_id = state->info.id;
      const std::string entity_id = state->info.entity_id;
      const std::string entity_type_name = state->info.entity_type;
      const SovdEntityType entity_type = trigger_entity_type(entity_type_name);
      const std::string resource_path = state->info.resource_path;
      // With an item source, a stored trigger that had no topic is read from its item. A reader that cannot answer yet
      // delivers nothing and is asked again, so it needs no deferred resolution.
      if (data_source_ && state->info.collection == "data" && !resource_path.empty() &&
          (!topic_transport_ || state->info.resolved_topic_name.empty())) {
        auto handle = data_source_->watch(entity_type, entity_id, data_item_name(resource_path),
                                          [this, entity_type, entity_id, resource_path](const nlohmann::json & sample) {
                                            notifier_.notify("data", entity_type, entity_id, resource_path, sample,
                                                             ChangeType::UPDATED);
                                          });
        if (handle) {
          topic_handles_[trigger_id] = std::move(handle);
        } else {
          std::string notice = "persistent trigger restore: trigger '";
          notice += trigger_id;
          notice += "' could not watch data item '";
          notice += resource_path;
          notice += "' of entity '";
          notice += entity_id;
          notice += "'. It stays active but cannot fire; delete it and recreate it.";
          warnings.push_back(std::move(notice));
        }
      } else if (topic_transport_ && state->info.collection == "data") {
        // Restored data triggers go through deferred resolution rather than
        // straight onto the persisted topic name. The entity belongs to a process
        // this gateway has not met yet, so the subscription attempt has to stay
        // open for as long as the record does, and deferred resolution is the
        // only path whose budget is tied to entity_seen. Subscribing here could
        // not honour that in any case: restore runs inside the constructor, the
        // transport's executor is wired after it returns, so the attempt would be
        // parked on a clock that starts now and runs out long before a late
        // entity arrives.
        if (!resource_path.empty()) {
          unresolved_data_triggers_.push_back({trigger_id, entity_id, entity_type_name, resource_path,
                                               std::chrono::steady_clock::now(), std::nullopt,
                                               /*waiting_reported=*/false});
        } else if (!state->info.resolved_topic_name.empty()) {
          // A stored row carrying a topic but no resource_path has nothing for
          // the entity cache to re-resolve, so the persisted topic is all there
          // is to go on.
          auto handle = topic_transport_->subscribe(
              state->info.resolved_topic_name, /*msg_type=*/"",
              [this, entity_type, entity_id, resource_path](const nlohmann::json & sample) {
                notifier_.notify("data", entity_type, entity_id, resource_path, sample, ChangeType::UPDATED);
              });
          if (handle) {
            topic_handles_[trigger_id] = std::move(handle);
          } else {
            warnings.push_back("persistent trigger restore: trigger '" + trigger_id + "' could not subscribe to '" +
                               state->info.resolved_topic_name +
                               "' and carries no resource_path to resolve again from. It stays active but cannot "
                               "fire; delete it and recreate it.");
          }
        }
      }

      triggers_[state->info.id] = std::move(state);
      ++restored;
    }
  }

  if (over_limit > 0) {
    warnings.push_back("persistent trigger restore: " + std::to_string(over_limit) +
                       " trigger(s) not restored because triggers.max_triggers (" +
                       std::to_string(config_.max_triggers) + ") is reached: " + over_limit_ids +
                       (over_limit > 10 ? " and more" : "") +
                       ". They stay in the store and are restored on a later start if there is room.");
  }

  if (warn_fn) {
    for (const auto & w : warnings) {
      warn_fn(w);
    }
  }

  return restored;
}

// ---------------------------------------------------------------------------
// Resource change evaluation
// ---------------------------------------------------------------------------

std::optional<bool> TriggerManager::evaluate_locked(TriggerState & state, const nlohmann::json & value) {
  // Extract value via JSON Pointer - skip evaluation if pointer doesn't match
  nlohmann::json extracted_value;
  if (state.info.path.empty()) {
    extracted_value = value;
  } else {
    try {
      auto ptr = nlohmann::json::json_pointer(state.info.path);
      if (!value.contains(ptr)) {
        return std::nullopt;
      }
      extracted_value = value[ptr];
    } catch (...) {
      return std::nullopt;  // Malformed pointer - skip evaluation
    }
  }

  auto evaluator = conditions_.get(state.info.condition_type);
  if (!evaluator) {
    return std::nullopt;
  }

  std::optional<nlohmann::json> prev_opt;
  if (state.has_previous_value) {
    prev_opt = state.previous_value;
  }
  const bool fired = evaluator->evaluate(prev_opt, extracted_value, state.info.condition_params);
  state.previous_value = std::move(extracted_value);
  state.has_previous_value = true;

  if (fired) {
    // Event counter feeds the SSE id: field for reconnection.
    state.event_counter.fetch_add(1);
    nlohmann::json envelope;
    envelope["timestamp"] = to_iso8601(std::chrono::system_clock::now());
    envelope["payload"] = value;
    // Every stream reads the log at its own cursor. It keeps the newest
    // kMaxPendingEvents: a stream that falls further behind is told how
    // many it lost (read_stream_events).
    state.events.push_back(StreamEvent{++state.newest_stream_id, std::move(envelope)});
    if (state.events.size() > TriggerState::kMaxPendingEvents) {
      state.events.pop_front();
    }
  }
  return fired;
}

TriggerManager::ReplayFetch TriggerManager::fetch_restore_replay(const TriggerState & state) {
  ReplayFetch fetch;
  RestoreReplayFn replay_fn;
  {
    std::lock_guard<std::mutex> lock(hierarchy_mutex_);
    auto it = restore_replay_fns_.find(state.info.collection);
    if (it != restore_replay_fns_.end()) {
      replay_fn = it->second;
    }
  }
  if (!replay_fn) {
    fetch.no_replay_fn = true;
    return fetch;
  }
  fetch.items = replay_fn(state.info.entity_type, state.info.entity_id);
  return fetch;
}

bool TriggerManager::replay_restored_locked(TriggerState & state, const ReplayFetch & fetch, ReplayOutcome & outcome) {
  // The sweep and the dispatch worker both fetch; the first one under the lock replays.
  if (!state.replay_pending.load()) {
    return false;
  }
  if (fetch.no_replay_fn) {
    state.replay_pending.store(false);
    return false;
  }
  if (!fetch.items) {
    return false;  // Entity not in the cache yet.
  }
  state.replay_pending.store(false);

  outcome.trigger_id = state.info.id;
  outcome.entity_id = state.info.entity_id;
  outcome.log_settings = state.info.log_settings;
  outcome.condition_type = state.info.condition_type;
  outcome.resource_uri = state.info.resource_uri;

  bool evaluated_any = false;
  bool ended = false;
  for (const auto & item : *fetch.items) {
    if (item.is_object()) {
      auto id_it = item.find("id");
      if (id_it != item.end() && id_it->is_string()) {
        state.replayed_ids.insert(id_it->get<std::string>());
      }
    }
    auto evaluated = evaluate_locked(state, item);
    if (!evaluated) {
      continue;
    }
    evaluated_any = true;
    if (!*evaluated) {
      continue;
    }
    ++outcome.log_entries;
    if (!state.info.multishot) {
      state.info.status = TriggerStatus::TERMINATED;
      state.active.store(false);
      ended = true;
      break;
    }
  }

  if (evaluated_any && config_.on_restart_behavior == "restore" && state.info.persistent) {
    outcome.saved_state = state.previous_value;
  }
  outcome.persist_terminated = ended && state.info.persistent;
  return ended;
}

void TriggerManager::finish_restore_replay(const ReplayOutcome & outcome) {
  // The rule of on_resource_change: the data was captured under state.mtx, the I/O runs after it is
  // released, so a slow plugin or store blocks no stream or evaluation of the trigger.
  if (outcome.log_settings.has_value() && log_manager_) {
    const auto & ls = *outcome.log_settings;
    for (size_t i = 0; i < outcome.log_entries; ++i) {
      try {
        log_manager_->add_log_entry(outcome.entity_id, ls.value("severity", "info"),
                                    ls.value("marker", "Trigger fired"),
                                    {{"trigger_id", outcome.trigger_id},
                                     {"condition_type", outcome.condition_type},
                                     {"resource", outcome.resource_uri}},
                                    notifier_sub_id_);
      } catch (...) {
        // Don't let log entry failure prevent trigger delivery
      }
    }
  }
  if (outcome.saved_state) {
    (void)store_.save_state(outcome.trigger_id, *outcome.saved_state);
  }
  if (outcome.persist_terminated) {
    nlohmann::json fields;
    fields["status"] = "TERMINATED";
    (void)store_.update(outcome.trigger_id, fields);
  }
}

void TriggerManager::on_resource_change(const ResourceChange & change) {
  if (shutdown_flag_.load()) {
    return;
  }

  // Collect candidate trigger IDs from the dispatch index
  std::vector<std::pair<std::string, std::shared_ptr<TriggerState>>> candidates;
  {
    std::lock_guard<std::mutex> lock(triggers_mutex_);

    // Gather trigger IDs from both exact match and catch-all keys
    std::unordered_set<std::string> candidate_ids;

    auto exact_key = dispatch_key(change.collection, change.entity_id);
    auto it_exact = dispatch_index_.find(exact_key);
    if (it_exact != dispatch_index_.end()) {
      candidate_ids.insert(it_exact->second.begin(), it_exact->second.end());
    }

    auto catchall_key = dispatch_key(change.collection, "");
    auto it_catchall = dispatch_index_.find(catchall_key);
    if (it_catchall != dispatch_index_.end()) {
      candidate_ids.insert(it_catchall->second.begin(), it_catchall->second.end());
    }

    // Resolve IDs to states
    for (const auto & tid : candidate_ids) {
      auto it = triggers_.find(tid);
      if (it != triggers_.end()) {
        candidates.emplace_back(tid, it->second);
      }
    }
  }

  // Collect terminated one-shot trigger IDs for post-loop cleanup
  std::vector<std::string> terminated_triggers;

  // Evaluate each candidate trigger
  for (auto & [trigger_id, state] : candidates) {
    std::unique_lock<std::mutex> sub_lock(state->mtx);

    // Skip terminated or inactive triggers
    if (state->info.status != TriggerStatus::ACTIVE || !state->active.load()) {
      continue;
    }

    // Check expiry - clean up fully (remove from dispatch index + triggers map)
    if (is_expired(*state)) {
      sub_lock.unlock();
      cleanup_expired_trigger(trigger_id, state);
      continue;
    }

    // Check resource_path match (if trigger specifies a specific resource)
    if (!state->info.resource_path.empty() && state->info.resource_path != change.resource_path) {
      continue;
    }

    // Check entity hierarchy match
    // Release sub_lock before calling matches_entity (it acquires hierarchy_mutex_)
    sub_lock.unlock();

    if (!matches_entity(*state, change)) {
      continue;
    }

    // A pending restore replay reads what the entity lists before state->mtx is taken.
    ReplayFetch replay_fetch;
    if (state->replay_pending.load()) {
      replay_fetch = fetch_restore_replay(*state);
    }

    // A restored trigger whose entity a live change finds has seen it, as it
    // would at the next sweep; the sweep can then remove it once it is gone.
    if (!state->entity_seen.load() && entity_exists(*state)) {
      state->entity_seen.store(true);
    }

    sub_lock.lock();

    // Re-check status after re-acquiring lock
    if (state->info.status != TriggerStatus::ACTIVE || !state->active.load()) {
      continue;
    }

    // A restored trigger replays what its entity lists before its first live
    // change, and skips the live changes it replayed. While the replay stays
    // pending the live change is not judged: the replay that succeeds lists
    // it, after the entries logged before it.
    if (state->replay_pending.load()) {
      ReplayOutcome outcome;
      const bool ended = replay_restored_locked(*state, replay_fetch, outcome);
      state->cv.notify_all();
      sub_lock.unlock();
      finish_restore_replay(outcome);
      if (ended) {
        terminated_triggers.push_back(trigger_id);
        continue;
      }
      sub_lock.lock();
      if (state->info.status != TriggerStatus::ACTIVE || !state->active.load() || state->replay_pending.load()) {
        continue;
      }
    }
    if (!state->replayed_ids.empty() && change.value.is_object()) {
      auto id_it = change.value.find("id");
      if (id_it != change.value.end() && id_it->is_string() && state->replayed_ids.count(id_it->get<std::string>())) {
        continue;
      }
    }

    auto evaluated = evaluate_locked(*state, change.value);
    if (!evaluated) {
      continue;
    }
    const bool fired = *evaluated;
    const bool should_persist_state = (config_.on_restart_behavior == "restore" && state->info.persistent);
    nlohmann::json previous_value_copy;
    if (should_persist_state) {
      previous_value_copy = state->previous_value;
    }

    if (fired) {
      // I6 fix: capture data under lock, then release before doing I/O.
      // This prevents store_.save_state() and log_manager_->add_log_entry()
      // from blocking SSE consumers that need state->mtx.
      bool should_terminate = !state->info.multishot;
      auto tid_copy = state->info.id;
      auto log_settings_copy = state->info.log_settings;
      auto entity_id_copy = state->info.entity_id;
      auto condition_type_copy = state->info.condition_type;
      auto resource_uri_copy = state->info.resource_uri;
      bool is_persistent = state->info.persistent;

      if (should_terminate) {
        state->info.status = TriggerStatus::TERMINATED;
        state->active.store(false);
      }

      sub_lock.unlock();

      // Wake SSE consumers
      state->cv.notify_all();

      // Schedule one-shot cleanup after evaluation loop completes
      if (should_terminate) {
        terminated_triggers.push_back(tid_copy);
      }

      // I/O operations outside state->mtx (I6 fix)
      if (should_persist_state) {
        (void)store_.save_state(tid_copy, previous_value_copy);
      }

      if (should_terminate && is_persistent) {
        nlohmann::json fields;
        fields["status"] = "TERMINATED";
        (void)store_.update(tid_copy, fields);
      }

      // The marker skips this manager's subscription, so it fires no trigger.
      if (log_settings_copy.has_value() && log_manager_) {
        auto & ls = *log_settings_copy;
        try {
          log_manager_->add_log_entry(
              entity_id_copy, ls.value("severity", "info"), ls.value("marker", "Trigger fired"),
              {{"trigger_id", tid_copy}, {"condition_type", condition_type_copy}, {"resource", resource_uri_copy}},
              notifier_sub_id_);
        } catch (...) {
          // Don't let log entry failure prevent trigger delivery
        }
      }
    } else {
      // Condition didn't fire - persist state if needed (I6: still move I/O outside lock)
      auto tid_copy = trigger_id;
      sub_lock.unlock();

      if (should_persist_state) {
        (void)store_.save_state(tid_copy, previous_value_copy);
      }
    }
  }

  // Clean up terminated one-shot triggers (outside all locks)
  for (const auto & tid : terminated_triggers) {
    remove(tid);
  }
}

}  // namespace ros2_medkit_gateway
