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

#include "ros2_medkit_gateway/core/managers/lock_manager.hpp"

#include "ros2_medkit_gateway/core/http/error_codes.hpp"

#include <algorithm>
#include <mutex>

namespace ros2_medkit_gateway {

LockManager::LockManager(const ThreadSafeEntityCache & cache, LockConfig config)
  : cache_(cache), config_(std::move(config)) {
}

std::string LockManager::generate_lock_id() {
  uint64_t id = next_id_.fetch_add(1, std::memory_order_relaxed);
  return "lock_" + std::to_string(id);
}

const char * lock_type_keyword(SovdEntityType type) {
  switch (type) {
    case SovdEntityType::AREA:
      return "area";
    case SovdEntityType::COMPONENT:
      return "component";
    case SovdEntityType::APP:
      return "app";
    case SovdEntityType::FUNCTION:
      return "function";
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return "unknown";
  }
}

EntityLockConfig LockManager::get_entity_config(const MemberRef & entity) const {
  // Entity-specific override takes precedence
  auto entity_it = config_.entity_overrides.find(entity);
  if (entity_it != config_.entity_overrides.end()) {
    return entity_it->second;
  }

  // Type-level default
  auto type_it = config_.type_defaults.find(lock_type_keyword(entity.type));
  if (type_it != config_.type_defaults.end()) {
    return type_it->second;
  }

  // Global defaults
  return EntityLockConfig{};
}

bool LockManager::lock_covers_collection(const LockInfo & lock, const std::string & collection) {
  // Empty scopes means all collections are locked
  if (lock.scopes.empty()) {
    return true;
  }
  return std::find(lock.scopes.begin(), lock.scopes.end(), collection) != lock.scopes.end();
}

tl::expected<LockInfo, LockError> LockManager::acquire(SovdEntityType entity_type, const std::string & entity_id,
                                                       const std::string & client_id,
                                                       const std::vector<std::string> & scopes, int expiration_seconds,
                                                       bool break_lock) {
  if (!config_.enabled) {
    return tl::make_unexpected(LockError{"lock-disabled", "Locking is not enabled on this gateway", 403, std::nullopt});
  }

  // A lock is kept by the entity's type and id. Without a type it would sit
  // under a key no route checks, and protect nothing.
  if (entity_type != SovdEntityType::AREA && entity_type != SovdEntityType::COMPONENT &&
      entity_type != SovdEntityType::APP && entity_type != SovdEntityType::FUNCTION) {
    return tl::make_unexpected(LockError{ERR_ENTITY_NOT_FOUND, "Entity not found", 404, std::nullopt});
  }

  // Validate scopes
  const auto & valid_scopes = valid_lock_scopes();
  for (const auto & scope : scopes) {
    if (valid_scopes.find(scope) == valid_scopes.end()) {
      return tl::make_unexpected(LockError{"invalid-scope", "Unknown scope: " + scope, 400, std::nullopt});
    }
  }

  const MemberRef key{entity_type, entity_id};
  EntityLockConfig entity_config = get_entity_config(key);

  // Determine effective max expiration
  int max_exp = entity_config.max_expiration > 0 ? entity_config.max_expiration : config_.default_max_expiration;

  // Validate expiration
  if (expiration_seconds <= 0) {
    return tl::make_unexpected(LockError{"invalid-expiration", "Expiration must be greater than 0", 400, std::nullopt});
  }
  if (expiration_seconds > max_exp) {
    return tl::make_unexpected(LockError{"invalid-expiration",
                                         "Expiration exceeds maximum allowed (" + std::to_string(max_exp) + "s)", 400,
                                         std::nullopt});
  }

  std::unique_lock<std::shared_mutex> write_lock(mutex_);

  // Check for existing lock
  auto existing_it = locks_.find(key);
  if (existing_it != locks_.end()) {
    auto now = std::chrono::steady_clock::now();

    // Expired lock: silently remove and proceed with new acquisition
    if (existing_it->second.expires_at <= now) {
      lock_id_index_.erase(existing_it->second.lock_id);
      locks_.erase(existing_it);
    } else {
      const auto & existing = existing_it->second;

      if (!break_lock) {
        return tl::make_unexpected(LockError{
            "lock-conflict", "Entity is already locked by client '" + existing.client_id + "'", 409, existing.lock_id});
      }

      // break_lock requested - check if the existing lock is breakable
      if (!existing.breakable) {
        return tl::make_unexpected(
            LockError{"lock-not-breakable", "Existing lock is not breakable", 409, existing.lock_id});
      }

      // Remove existing lock
      lock_id_index_.erase(existing.lock_id);
      locks_.erase(existing_it);
    }
  }

  // Create new lock
  auto now = std::chrono::steady_clock::now();
  LockInfo info;
  info.lock_id = generate_lock_id();
  info.entity_id = entity_id;
  info.entity_type = entity_type;
  info.client_id = client_id;
  info.scopes = scopes;
  info.breakable = entity_config.breakable;
  info.created_at = now;
  info.expires_at = now + std::chrono::seconds(expiration_seconds);
  info.expiration_seconds = expiration_seconds;

  // Insert into primary storage and secondary index
  lock_id_index_[info.lock_id] = key;
  locks_[key] = info;

  return info;
}

tl::expected<void, LockError> LockManager::release(SovdEntityType entity_type, const std::string & entity_id,
                                                   const std::string & client_id) {
  if (!config_.enabled) {
    return tl::make_unexpected(LockError{"lock-disabled", "Locking is not enabled on this gateway", 403, std::nullopt});
  }

  std::unique_lock<std::shared_mutex> write_lock(mutex_);

  auto it = locks_.find(MemberRef{entity_type, entity_id});
  if (it == locks_.end()) {
    return tl::make_unexpected(
        LockError{"lock-not-found", "No lock exists for entity '" + entity_id + "'", 404, std::nullopt});
  }

  if (it->second.client_id != client_id) {
    return tl::make_unexpected(
        LockError{"lock-not-owner", "Lock is owned by a different client", 403, it->second.lock_id});
  }

  // Remove from secondary index and primary storage
  lock_id_index_.erase(it->second.lock_id);
  locks_.erase(it);

  return {};
}

tl::expected<LockInfo, LockError> LockManager::extend(SovdEntityType entity_type, const std::string & entity_id,
                                                      const std::string & client_id, int additional_seconds) {
  if (!config_.enabled) {
    return tl::make_unexpected(LockError{"lock-disabled", "Locking is not enabled on this gateway", 403, std::nullopt});
  }

  if (additional_seconds <= 0) {
    return tl::make_unexpected(
        LockError{"invalid-expiration", "Extension duration must be greater than 0", 400, std::nullopt});
  }

  // Enforce max expiration (same cap as acquire)
  const MemberRef key{entity_type, entity_id};
  auto entity_cfg = get_entity_config(key);
  int max_exp = entity_cfg.max_expiration > 0 ? entity_cfg.max_expiration : config_.default_max_expiration;
  if (additional_seconds > max_exp) {
    return tl::make_unexpected(LockError{"invalid-expiration",
                                         "Extension duration " + std::to_string(additional_seconds) +
                                             "s exceeds maximum " + std::to_string(max_exp) + "s",
                                         400, std::nullopt});
  }

  std::unique_lock<std::shared_mutex> write_lock(mutex_);

  auto it = locks_.find(key);
  if (it == locks_.end()) {
    return tl::make_unexpected(
        LockError{"lock-not-found", "No lock exists for entity '" + entity_id + "'", 404, std::nullopt});
  }

  // Expired lock is effectively not found
  auto now = std::chrono::steady_clock::now();
  if (it->second.expires_at <= now) {
    lock_id_index_.erase(it->second.lock_id);
    locks_.erase(it);
    return tl::make_unexpected(
        LockError{"lock-not-found", "Lock has expired for entity '" + entity_id + "'", 404, std::nullopt});
  }

  if (it->second.client_id != client_id) {
    return tl::make_unexpected(
        LockError{"lock-not-owner", "Lock is owned by a different client", 403, it->second.lock_id});
  }
  it->second.expires_at = now + std::chrono::seconds(additional_seconds);
  it->second.expiration_seconds = additional_seconds;

  return it->second;
}

std::optional<LockInfo> LockManager::get_lock(SovdEntityType entity_type, const std::string & entity_id) const {
  std::shared_lock<std::shared_mutex> read_lock(mutex_);

  auto it = locks_.find(MemberRef{entity_type, entity_id});
  if (it == locks_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<LockInfo> LockManager::get_lock_by_id(const std::string & lock_id) const {
  std::shared_lock<std::shared_mutex> read_lock(mutex_);

  auto idx_it = lock_id_index_.find(lock_id);
  if (idx_it == lock_id_index_.end()) {
    return std::nullopt;
  }

  auto lock_it = locks_.find(idx_it->second);
  if (lock_it == locks_.end()) {
    return std::nullopt;  // Should not happen, but defensive
  }
  return lock_it->second;
}

LockAccessResult LockManager::check_access(SovdEntityType entity_type, const std::string & entity_id,
                                           const std::string & client_id, const std::string & collection) const {
  return check_types({entity_type}, entity_id, client_id, collection, false);
}

LockAccessResult LockManager::check_shared_access(const std::vector<SovdEntityType> & entity_types,
                                                  const std::string & entity_id, const std::string & client_id,
                                                  const std::string & collection) const {
  return check_types(entity_types, entity_id, client_id, collection, true);
}

LockAccessResult LockManager::check_types(const std::vector<SovdEntityType> & entity_types,
                                          const std::string & entity_id, const std::string & client_id,
                                          const std::string & collection, bool any_type_lock) const {
  if (!config_.enabled) {
    return LockAccessResult{true, "", "", ""};
  }

  std::shared_lock<std::shared_mutex> read_lock(mutex_);
  const auto now = std::chrono::steady_clock::now();

  // Phase 1: Check lock_required - if the config of one of the entities requires a lock for this collection,
  // the client must hold a lock on one of them to proceed. Enforcement is opt-in via manifest lock: section
  // (no default required_scopes in gateway_params.yaml).
  const auto requires_lock = [&](SovdEntityType type) {
    const auto cfg = get_entity_config(MemberRef{type, entity_id});
    return std::find(cfg.required_scopes.begin(), cfg.required_scopes.end(), collection) != cfg.required_scopes.end();
  };
  const auto holds_lock = [&](SovdEntityType type) {
    auto it = locks_.find(MemberRef{type, entity_id});
    return it != locks_.end() && it->second.client_id == client_id && it->second.expires_at > now;
  };
  if (std::any_of(entity_types.begin(), entity_types.end(), requires_lock) &&
      std::none_of(entity_types.begin(), entity_types.end(), holds_lock)) {
    return LockAccessResult{false, "", "A lock is required for " + collection + " on this entity", "lock-required"};
  }

  // Phase 2: Check lock conflict on each entity - walk up parent chain
  auto check_entity = [&](const MemberRef & checked) -> std::optional<LockAccessResult> {
    auto it = locks_.find(checked);
    if (it == locks_.end()) {
      return std::nullopt;
    }
    const auto & lock = it->second;

    // Skip expired locks (cleanup timer hasn't run yet)
    if (lock.expires_at <= now) {
      return std::nullopt;
    }

    // Owner always has access
    if (lock.client_id == client_id) {
      return std::nullopt;
    }

    // Check if the lock covers the requested collection
    if (lock_covers_collection(lock, collection)) {
      return LockAccessResult{false, lock.lock_id, "Entity '" + checked.id + "' is locked by another client",
                              "lock-conflict"};
    }

    return std::nullopt;
  };

  // Walk up the parent chain of each entity by its type:
  // App -> Component -> Area, Component -> Area. A Component sharing an App's
  // id is not the App, and is not walked from it.
  auto check_area_of_component = [&](const std::string & component_id) -> std::optional<LockAccessResult> {
    auto component = cache_.get_component(component_id);
    if (component.has_value() && !component->area.empty()) {
      return check_entity(MemberRef{SovdEntityType::AREA, component->area});
    }
    return std::nullopt;
  };
  for (auto entity_type : entity_types) {
    if (auto result = check_entity(MemberRef{entity_type, entity_id})) {
      return *result;
    }
    if (entity_type == SovdEntityType::APP) {
      auto app = cache_.get_app(entity_id);
      if (app.has_value() && !app->component_id.empty()) {
        if (auto result = check_entity(MemberRef{SovdEntityType::COMPONENT, app->component_id})) {
          return *result;
        }
        if (auto result = check_area_of_component(app->component_id)) {
          return *result;
        }
      }
    } else if (entity_type == SovdEntityType::COMPONENT) {
      if (auto result = check_area_of_component(entity_id)) {
        return *result;
      }
    }
  }

  // A lock stays until it expires, also after its entity left discovery, and
  // the entities of the id share the collection: it still guards them.
  if (any_type_lock) {
    for (auto type : {SovdEntityType::AREA, SovdEntityType::COMPONENT, SovdEntityType::APP, SovdEntityType::FUNCTION}) {
      if (std::find(entity_types.begin(), entity_types.end(), type) != entity_types.end()) {
        continue;
      }
      if (auto result = check_entity(MemberRef{type, entity_id})) {
        return *result;
      }
    }
  }

  return LockAccessResult{true, "", "", ""};
}

std::vector<ExpiredLockInfo> LockManager::cleanup_expired() {
  std::vector<ExpiredLockInfo> expired;

  std::unique_lock<std::shared_mutex> write_lock(mutex_);

  auto now = std::chrono::steady_clock::now();
  auto it = locks_.begin();
  while (it != locks_.end()) {
    if (it->second.expires_at <= now) {
      expired.push_back(ExpiredLockInfo{it->second.lock_id, it->second.entity_id, it->second.entity_type,
                                        it->second.client_id, it->second.scopes});
      lock_id_index_.erase(it->second.lock_id);
      it = locks_.erase(it);
    } else {
      ++it;
    }
  }

  return expired;
}

}  // namespace ros2_medkit_gateway
