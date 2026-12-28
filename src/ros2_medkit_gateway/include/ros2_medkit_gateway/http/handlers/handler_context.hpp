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

#include <httplib.h>

#include <iomanip>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <tl/expected.hpp>

#include <vector>

#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"
#include "ros2_medkit_gateway/core/auth/auth_config.hpp"
#include "ros2_medkit_gateway/core/auth/auth_manager.hpp"
#include "ros2_medkit_gateway/core/auth/role_policy.hpp"
#include "ros2_medkit_gateway/core/auth/role_view.hpp"
#include "ros2_medkit_gateway/core/config.hpp"
#include "ros2_medkit_gateway/core/gateway_services.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/http_utils.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"
#include "ros2_medkit_gateway/core/managers/lock_manager.hpp"
#include "ros2_medkit_gateway/core/models/entity_capabilities.hpp"
#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/core/models/error_info.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/resource_switches.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

namespace ros2_medkit_gateway {

/**
 * @brief Entity type enumeration for SOVD entities
 * @note This is the legacy EntityType enum. For new code, prefer using SovdEntityType.
 */
enum class EntityType { COMPONENT, APP, AREA, FUNCTION, UNKNOWN };

/**
 * @brief Convert legacy EntityType to SovdEntityType
 */
inline SovdEntityType to_sovd_entity_type(EntityType type) {
  switch (type) {
    case EntityType::COMPONENT:
      return SovdEntityType::COMPONENT;
    case EntityType::APP:
      return SovdEntityType::APP;
    case EntityType::AREA:
      return SovdEntityType::AREA;
    case EntityType::FUNCTION:
      return SovdEntityType::FUNCTION;
    case EntityType::UNKNOWN:
    default:
      return SovdEntityType::UNKNOWN;
  }
}

/// What validate_entity_for_route does with an App or a Component whose gateway
/// is silent and that is in the tree only from that gateway's declaration.
enum class RetainedAccess {
  kRefuse,            ///< 504 not-responding: the request cannot arrive.
  kServeDeclaration,  ///< Hand the entity back; the handler answers from the declaration.
};

/**
 * @brief Information about a resolved entity
 */
struct EntityInfo {
  EntityType type{EntityType::UNKNOWN};
  std::string id;
  std::string namespace_path;
  std::string fqn;         ///< Fully qualified name (for ROS 2 nodes)
  std::string id_field;    ///< JSON field name for ID ("component_id", "app_id", etc.)
  std::string error_name;  ///< Human-readable name for errors ("Component", "App", etc.)

  // Peer aggregation fields
  bool is_remote{false};  ///< True if entity was discovered from a peer gateway
  /// False when a request addressed to the entity cannot arrive: its gateway is
  /// silent and the entity is in the tree only from that gateway's declaration.
  /// Read off the entity found, so it is the reachability of the entity of the
  /// route's type, from the same cache generation as the rest of this info.
  bool available{true};
  std::string peer_url;   ///< Base URL of the peer (e.g., "http://localhost:8081")
  std::string peer_name;  ///< Peer name for metadata (e.g., "subsystem_b")
  /// The peers that contribute the entity and the ID each knows it by, read
  /// off the cached entity this info was built from. A per-entity fan-out asks
  /// these peers and no other, so it targets the same cache generation the
  /// request was validated against. Empty without aggregation.
  std::vector<PeerTarget> peer_targets;
  /// The members of a retained Area or Function that a peer serves, each where
  /// that peer serves it. Set for a read of one of its member-served
  /// collections; the list fan-outs ask these routes too. Empty otherwise.
  std::vector<PeerMemberRoute> member_routes;
  /// The peer ID index of the cache generation the entity was found in, set
  /// by validate_entity_for_route. What a peer answers for this request is
  /// read against it (served_member_id, rewrite_to_served_ids): a refresh
  /// that lands while the answer is on its way can rename or drop the entity
  /// the request named, and the newest index would then name another one.
  std::shared_ptr<const PeerIdIndex> peer_ids;

  // Plugin routing fields
  bool is_plugin{false};    ///< True if entity is owned by a plugin
  std::string plugin_name;  ///< Plugin name (empty if not plugin-owned)

  /**
   * @brief Get SovdEntityType equivalent
   */
  SovdEntityType sovd_type() const {
    return to_sovd_entity_type(type);
  }

  /**
   * @brief Check if entity supports a resource collection
   */
  bool supports_collection(ResourceCollection col) const {
    return EntityCapabilities::for_type(sovd_type()).supports_collection(col);
  }
};

// Forward declarations
class AuthManager;
class BulkDataStore;
class AggregationManager;

namespace handlers {

/**
 * @brief Where a request addressed to one member of an aggregating entity is
 *        served.
 *
 * An aggregating entity - a merged Function, an Area, a Component with members -
 * has no resources of its own; it lists what its members provide, under ids that
 * name the member. Such an entity is deliberately absent from the routing table,
 * because routing it whole to one peer would discard every member the other
 * contributors hold. The member, however, has exactly one owner, and that owner
 * is the only gateway whose ROS graph carries the topic or service behind the id.
 */
enum class MemberDispatch {
  kServeLocally,  ///< This gateway owns the member; the handler continues.
  kForwarded,     ///< The owning peer answered; the wire is committed.
};

/**
 * @brief Shared context for all HTTP handlers
 *
 * Provides access to the gateway services, configuration, and common utilities
 * that handlers need to process requests.
 */
class HandlerContext {
 public:
  HandlerContext(GatewayServices & services, const CorsConfig & cors_config, const AuthConfig & auth_config,
                 const TlsConfig & tls_config, AuthManager * auth_manager, BulkDataStore * bulk_data_store = nullptr)
    : services_(services)
    , cors_config_(cors_config)
    , auth_config_(auth_config)
    , tls_config_(tls_config)
    , auth_manager_(auth_manager)
    , bulk_data_store_(bulk_data_store) {
    turn_off_features_not_running(resource_switches_, services_);
  }

  /// Get the gateway services
  GatewayServices & services() const {
    return services_;
  }

  /// Get CORS configuration
  const CorsConfig & cors_config() const {
    return cors_config_;
  }

  /// Get authentication configuration
  const AuthConfig & auth_config() const {
    return auth_config_;
  }

  /// The resources this gateway does not serve: the host's
  /// `<resource>.enabled` switches, plus every feature whose manager `services`
  /// does not hold, so nothing is served without one.
  const ResourceSwitches & resource_switches() const {
    return resource_switches_;
  }

  void set_resource_switches(ResourceSwitches switches) {
    turn_off_features_not_running(switches, services_);
    resource_switches_ = std::move(switches);
  }

  /// Get TLS configuration
  const TlsConfig & tls_config() const {
    return tls_config_;
  }

  /// Get authentication manager (may be nullptr if auth disabled)
  AuthManager * auth_manager() const {
    return auth_manager_;
  }

  /// Get bulk data store (may be nullptr if not configured)
  BulkDataStore * bulk_data_store() const {
    return bulk_data_store_;
  }

  /// Set the aggregation manager (non-owning, null when aggregation disabled)
  void set_aggregation_manager(AggregationManager * mgr) {
    aggregation_mgr_ = mgr;
  }

  /// Get the aggregation manager (may be nullptr if aggregation disabled)
  AggregationManager * aggregation_manager() const {
    return aggregation_mgr_;
  }

  /**
   * @brief Validate entity ID (component_id, area_id, etc.)
   * @param entity_id The ID to validate
   * @return Empty if valid, error message otherwise
   */
  tl::expected<void, std::string> validate_entity_id(const std::string & entity_id) const;

  /**
   * @brief Get namespace path for a component
   * @param component_id Component ID
   * @return Namespace path or error message
   * @deprecated Use get_entity_info instead for unified entity handling
   */
  tl::expected<std::string, std::string> get_component_namespace_path(const std::string & component_id) const;

  /**
   * @brief Get information about any entity (Component, App, Area, Function)
   *
   * If expected_type is specified, searches ONLY in that collection.
   * If expected_type is UNKNOWN (default), searches all types in order:
   * Component, App, Area, Function - returns the first match found.
   *
   * @param entity_id Entity ID to look up
   * @param expected_type Optional: restrict search to specific entity type
   * @return EntityInfo with resolved details, or EntityInfo with UNKNOWN type if not found
   */
  EntityInfo get_entity_info(const std::string & entity_id,
                             SovdEntityType expected_type = SovdEntityType::UNKNOWN) const;

  /// Resolve against an already captured cache, for callers that need
  /// entity information from the same generation as their other queries.
  EntityInfo get_entity_info(const std::string & entity_id, SovdEntityType expected_type,
                             const ThreadSafeEntityCache & cache) const;

  /**
   * @brief The capability names a peer's entity detail lists, asked of its peer.
   *
   * For an entity this gateway serves from a peer: the request for one of its
   * resources is forwarded there, so it is served only when the peer lists it
   * too. nullopt for a local entity, without aggregation, for an entity its peer
   * no longer answers for, and when the peer does not answer with a detail.
   * @param entity Entity information (from get_entity_info)
   * @param auth_header Authorization value presented to the peer (empty to omit)
   */
  std::optional<std::vector<std::string>> peer_capability_names(const EntityInfo & entity,
                                                                const std::string & auth_header) const;

  /**
   * @brief Validate that entity supports a resource collection (typed variant).
   *
   * Returns a populated ErrorInfo (HTTP 400, ERR_COLLECTION_NOT_SUPPORTED) when
   * the entity type does not support the collection. The typed router serializes
   * the error onto the wire; this method never touches an httplib::Response.
   *
   * @param entity Entity information (from get_entity_info)
   * @param collection Resource collection to validate
   * @return Empty success on support, ErrorInfo on rejection.
   */
  static tl::expected<void, ErrorInfo> validate_collection_access_typed(const EntityInfo & entity,
                                                                        ResourceCollection collection);

  /**
   * @brief Validate lock access for a mutating operation.
   *
   * Two-phase check:
   * 1. If locking disabled (no LockManager), allows access.
   * 2. Extracts X-Client-Id header, checks check_lock_access().
   *
   * On denial, returns a populated ErrorInfo (HTTP 409 with either
   * ERR_LOCK_BROKEN or ERR_INVALID_REQUEST). The method never touches an
   * httplib::Response; the typed router serializes the ErrorInfo onto the
   * wire. Locking is always local, so there is no Forwarded variant.
   *
   * @param req Typed HTTP request (for X-Client-Id header).
   * @param entity Entity being accessed.
   * @param collection Resource collection being mutated (e.g. "configurations").
   * @return Empty success on allow, ErrorInfo on denial.
   */
  tl::expected<void, ErrorInfo> validate_lock_access(const http::TypedRequest & req, const EntityInfo & entity,
                                                     const std::string & collection);

  /// validate_lock_access() for the entity with id @p entity_id, of the first type
  /// that holds it (Component, App, Area, Function). Meant for the shared
  /// collections ("faults", "logs", "bulk-data"), which check every such type.
  tl::expected<void, ErrorInfo> validate_lock_access(const http::TypedRequest & req, const std::string & entity_id,
                                                     const std::string & collection);

  /// validate_lock_access() for the entity @p entity_type / @p entity_id.
  tl::expected<void, ErrorInfo> validate_lock_access(const http::TypedRequest & req, SovdEntityType entity_type,
                                                     const std::string & entity_id, const std::string & collection);

  /**
   * @brief Lock check of a write of `client_id` to `collection` of the entity `entity_type` / `entity_id`.
   *
   * For "bulk-data", "logs" and "faults", which the entities of one id share, it checks the entities of every
   * type that holds the id and a lock on the id under any type (LockManager::check_shared_access()). For any
   * other collection it checks the entity alone (LockManager::check_access()). Allows all without a LockManager.
   */
  LockAccessResult check_lock_access(SovdEntityType entity_type, const std::string & entity_id,
                                     const std::string & client_id, const std::string & collection) const;

  /**
   * @brief Validate entity exists and matches expected route type (typed variant).
   *
   * Unified validation helper that:
   * 1. Validates the entity ID format.
   * 2. Looks up the entity in the expected collection (based on route path).
   * 3. For remote entities (aggregation), forwards the request to the peer
   *    gateway, writes the proxied response to the underlying httplib::Response,
   *    and returns Forwarded so the caller knows the wire is committed.
   * 4. On local failure, returns a populated ErrorInfo without touching the
   *    response. The typed router serializes the error.
   *
   * The success branch carries the resolved EntityInfo. The error branch is a
   * variant of:
   *   - ErrorInfo  - local validation failure (400 invalid-parameter, 404
   *                  entity-not-found). Caller serializes via write_generic_error.
   *   - Forwarded  - request was proxied to a peer; the response is already
   *                  written and the caller must return immediately without
   *                  touching the response further.
   *
   * The Forwarded path is the one place the validator still mutates the
   * underlying httplib::Response. Aggregation could not be modeled cleanly any
   * other way without either (a) returning the proxied bytes as a buffered
   * payload (loses streaming and headers) or (b) exposing the response object
   * to the caller (defeats the typed surface). Keeping the proxy write inside
   * the validator preserves the historical aggregation behavior bit-for-bit.
   *
   * An entity whose gateway is silent (EntityInfo::available false) is never
   * forwarded. An Area or a Function is handed back, to be served here from
   * the retained declaration and through its members. An App or a Component
   * answers 504 `not-responding`, unless `retained` asks for the entity to be
   * handed back so the handler can answer from the declaration.
   *
   * @param req Typed HTTP request (used to extract expected type from path and
   *            to drive the forward proxy).
   * @param entity_id Entity ID to validate.
   * @param retained What to do with an App or Component whose gateway is silent.
   * @return EntityInfo on local success, or an error variant indicating local
   *         failure (ErrorInfo) vs. peer forwarding completed (Forwarded).
   */
  http::ValidatorResult<EntityInfo> validate_entity_for_route(const http::TypedRequest & req,
                                                              const std::string & entity_id,
                                                              RetainedAccess retained = RetainedAccess::kRefuse) const;

  /**
   * @brief Serve a member-qualified request on the gateway that owns the member.
   *
   * `validate_entity_for_route` routes a whole entity, which is the wrong unit
   * for an aggregating one: the entity is a view whose members can sit on
   * different gateways, so the routing table deliberately holds no entry for it
   * and every request lands here. The member is the unit that has an owner, so
   * the request is re-addressed to the member's own entity route - `/apps/{id}/...`
   * or `/components/{id}/...` - on that owner. Anything the local walk knows about
   * a member another gateway runs is at best a declaration; the topic and the
   * service themselves only exist over there.
   *
   * Reachability is answered before anything is sent. A member retained while
   * its gateway is silent is still in the tree and still addressable, and the
   * honest answer is that it cannot be reached - forwarding to a dead peer would
   * dress that up as a 502, which blames this gateway for a link that is down.
   *
   * @param req Typed request supplying method, headers, body and query.
   * @param member Member the id named, by type and id: an App and a Component
   *        may share an id. An empty id means the id named none.
   * @param member_resource_path Path below the member entity, without a leading
   *        slash (e.g. `data/chassis/brakes/pressure`,
   *        `operations/calibrate/executions`).
   * @param error_params Parameters to attach to the `not-responding` body so a
   *        caller learns which request could not be served.
   * @param forwarded_to When not null and kForwarded is returned, set to the
   *        peer route the request went to, read with the member it forwarded.
   * @return kServeLocally when the handler must carry on, kForwarded when the
   *         peer's response is already on the wire, or a 504 ErrorInfo when the
   *         member's gateway is silent.
   */
  http::Result<MemberDispatch> dispatch_to_member(const http::TypedRequest & req, const MemberRef & member,
                                                  const std::string & member_resource_path, nlohmann::json error_params,
                                                  PeerMemberRoute * forwarded_to = nullptr) const;

  /// The answer a forward of the current request put on the wire, as this
  /// gateway serves it. Nullptr when the framework installed no response sink.
  /// Meaningful only after a call that returned kForwarded.
  const httplib::Response * forwarded_answer() const;

  /// The route dispatch_to_member forwards a request for `member` to, read off
  /// the cached member of that type the same way. Nullopt for a member this
  /// gateway serves itself or does not hold.
  std::optional<PeerMemberRoute> peer_route_of_member(const MemberRef & member) const;

  /// Forward the request to `route`, at `member_resource_path` below the
  /// member, for a member the cache no longer holds: `route` was read while it
  /// held it. kServeLocally only without aggregation.
  http::Result<MemberDispatch> dispatch_to_peer_route(const http::TypedRequest & req, const PeerMemberRoute & route,
                                                      const std::string & member_resource_path) const;

  /**
   * @brief Build the framework-internal sentinel error that typed handlers
   *        return after the validator's Forwarded path already committed the
   *        proxied wire response.
   *
   * Typed handlers use this helper so the typed `Result<T>` shape can
   * propagate the validator's `Forwarded` variant without re-rendering the
   * body. The wrapper in RouteRegistry detects the sentinel via its error
   * code (ERR_X_INTERNAL_FORWARDED) and skips error rendering.
   *
   * @return ErrorInfo with the sentinel code and `http_status == 0`.
   */
  static ErrorInfo forwarded_sentinel_error() {
    ErrorInfo info;
    info.code = ERR_X_INTERNAL_FORWARDED;
    info.message = "internal: response already forwarded to peer";
    info.http_status = 0;
    return info;
  }

  /// The role of the caller of a request that passed authentication.
  struct Caller {
    UserRole role;
    bool narrowed;  ///< the role has a list that is not the default
  };

  /// The caller, or nullopt when no role policy is in force (auth off, or every
  /// list at its default and `auth.hide_inaccessible` off). The token is
  /// validated again here; a failure is a 401 `rbac_refusal`.
  tl::expected<std::optional<Caller>, ErrorInfo> caller(const http::TypedRequest & req) const;

  /// What the caller may see. Hides nothing without `auth.hide_inaccessible` or for admin.
  /// With the flag, a role whose own `GET` list is narrowed sees only what it may read, and
  /// every role but admin gets its `/docs` cut. The error is the one of `caller`.
  tl::expected<auth::RoleView, ErrorInfo> view(const http::TypedRequest & req) const;

  /// An RBAC refusal raised in a handler. It is rendered as the middleware's
  /// OAuth2 body: 403 `insufficient_scope`, or 401 `invalid_token`.
  static ErrorInfo rbac_refusal(int http_status, const std::string & message) {
    ErrorInfo info;
    info.code = ERR_X_INTERNAL_RBAC_REFUSAL;
    info.message = message;
    info.http_status = http_status;
    return info;
  }

  /**
   * @brief Set CORS headers on response if origin is allowed
   * @param res HTTP response
   * @param origin Origin header value
   */
  /// False when the member is only present because a peer's declaration is
  /// being retained while that peer is silent. The member is looked up by its
  /// type: by id alone a Component retained from a silent peer would read the
  /// reachability of an App sharing its id.
  bool is_member_available(const MemberRef & member) const;

  /// True when at least one member of the grouping `entity` can be reached.
  bool has_available_member(const EntityInfo & entity) const;

  /// The routes of the members of the grouping `entity` that can be reached and
  /// that a peer serves. An App whose Component is routed to the same peer is
  /// left out: that Component's own route answers for the Apps it hosts there.
  std::vector<PeerMemberRoute> reachable_peer_member_routes(const EntityInfo & entity) const;

  void set_cors_headers(httplib::Response & res, const std::string & origin) const;

  /**
   * @brief Check if origin is allowed by CORS config
   * @param origin Origin header value
   * @return true if allowed
   */
  bool is_origin_allowed(const std::string & origin) const;

  /**
   * @brief Get logger for handlers
   */
  static const log::Logger & logger() {
    static const log::Logger instance("rest_server");
    return instance;
  }

  /**
   * @brief Resolve a list of app IDs to the fault-reporting sources they own.
   *
   * Each app resolves through `faults::resolve_app_source_fqn()`: its
   * `effective_fqn()`, or its bare entity id when the app is external (a
   * plugin-introspected asset that reports under that id). Apps that are
   * missing from the cache or that own no source are skipped silently. The
   * returned vector preserves the input app_ids order (minus skipped entries)
   * and may be empty. Duplicate sources from manifest / runtime double-binds
   * are collapsed so they do not produce repeated downstream queries.
   *
   * Order-preserving wrapper over the shared per-app rule for callers that
   * resolve an explicit app-id list; whole-entity resolution goes through
   * `resolve_entity_source_fqns`. Static + public for direct unit testing
   * without standing up a full GatewayNode fixture.
   *
   * @param cache Entity cache to look up apps in
   * @param app_ids App IDs to resolve
   * @return Source FQNs for the apps that resolved
   */
  static std::vector<std::string> resolve_app_host_fqns(const ThreadSafeEntityCache & cache,
                                                        const std::vector<std::string> & app_ids);

  /**
   * @brief Resolve an entity to the set of reporting sources it owns.
   *
   * Thin adapter over `faults::resolve_entity_source_fqns` (the per-type
   * mapping - incl. the external bare-id rule, subarea recursion and
   * component-hosted functions - is documented there). Used by fault, log and
   * bulk-data handlers so per-entity routes never expose resources reported
   * from outside the addressed entity.
   *
   * Apps that own no source are silently dropped from the set so the scope
   * check cannot match arbitrary FQNs against an empty prefix.
   *
   * An empty result means "no sources are in scope" and callers must NEVER
   * interpret that as "no filter" - any fault must be treated as out of
   * scope. The exact response (404 for per-fault routes, an empty `items`
   * array for collection lists, 204 for collection clears) is up to the
   * caller.
   *
   * @param cache Entity cache for lookups
   * @param entity Resolved entity info (from `validate_entity_for_route`)
   * @return Set of sources that uniquely scopes faults to this entity
   */
  static std::set<std::string> resolve_entity_source_fqns(const ThreadSafeEntityCache & cache,
                                                          const EntityInfo & entity);

 private:
  GatewayServices & services_;
  CorsConfig cors_config_;
  AuthConfig auth_config_;
  ResourceSwitches resource_switches_;
  TlsConfig tls_config_;
  AuthManager * auth_manager_;
  BulkDataStore * bulk_data_store_;
  AggregationManager * aggregation_mgr_{nullptr};  ///< Non-owning, null when aggregation disabled
};

}  // namespace handlers
}  // namespace ros2_medkit_gateway
