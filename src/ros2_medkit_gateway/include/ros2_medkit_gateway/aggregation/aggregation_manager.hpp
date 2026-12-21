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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ros2_medkit_gateway/core/aggregation/classification.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_client.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_id_index.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"
#include "ros2_medkit_gateway/dto/aggregation.hpp"

namespace ros2_medkit_gateway {

/// Instance ids of the gateways a global `GET /faults` fan-out has already
/// passed through, comma-separated. A gateway that finds its own id here has
/// its faults in the answer already; one that does not answers for itself and
/// for its own peers. See `plan_global_fault_fan_out`.
inline constexpr const char * kFanOutVisitedHeader = "X-Medkit-Fan-Out-Visited";

/// The ids on an `X-Medkit-Fan-Out-Visited` value, trimmed, empty entries dropped.
inline std::vector<std::string> split_fan_out_visited(const std::string & value) {
  std::vector<std::string> ids;
  for (size_t start = 0; start <= value.size();) {
    auto end = value.find(',', start);
    if (end == std::string::npos) {
      end = value.size();
    }
    std::string id = value.substr(start, end - start);
    id.erase(0, id.find_first_not_of(" \t"));
    id.erase(id.find_last_not_of(" \t") + 1);
    if (!id.empty()) {
      ids.push_back(std::move(id));
    }
    start = end + 1;
  }
  return ids;
}

/// A peer's name and where to reach it.
struct PeerEndpoint {
  std::string name;
  std::string url;
};

/**
 * @brief Configuration for peer aggregation
 */
struct AggregationConfig {
  bool enabled{false};

  /// Connect budget for every peer call, and the read budget for the peer's
  /// description of itself: discovery, health and collection fan-out.
  int timeout_ms{2000};

  /// Read budget for a forwarded request. Sized above a peer gateway's own
  /// `service_call_timeout_sec` default of 10 s, because what a
  /// forward waits for is the peer doing that work.
  int forward_timeout_ms{15000};

  /// Write budget for every peer call.
  int write_timeout_ms{5000};

  /// The longest one request to a peer may run, however steadily the peer
  /// keeps sending (PeerTimeouts::request_deadline_ms).
  int request_deadline_ms{30000};

  /// The fixed part of the longest one entity fetch from a peer may run, all
  /// its requests together (PeerTimeouts::fetch_deadline_ms).
  int fetch_deadline_ms{10000};

  /// The part of the fetch deadline per entity the peer's lists name
  /// (PeerTimeouts::fetch_deadline_per_entity_ms).
  int fetch_deadline_per_entity_ms{5};

  /// The budgets above in the shape PeerClient takes them.
  ///
  /// The connect budget is capped at kConnectCapMs rather than following
  /// `timeout_ms`. A peer that cannot complete a TCP handshake in a second is
  /// out of reach whatever the request wanted, and the cap also bounds how far
  /// a `Read` failure can be misattributed: cpp-httplib reports one elapsed
  /// time for connect plus read, so a handshake that ate most of a read budget
  /// before the peer died would otherwise read as a timeout. With the cap that
  /// window is a second instead of the whole metadata budget, and a handshake
  /// slower than the cap fails as a connect timeout, which is named correctly.
  PeerTimeouts peer_timeouts() const {
    constexpr int kConnectCapMs = 1000;
    return PeerTimeouts{std::min(timeout_ms, kConnectCapMs),
                        timeout_ms,
                        forward_timeout_ms,
                        write_timeout_ms,
                        request_deadline_ms,
                        fetch_deadline_ms,
                        fetch_deadline_per_entity_ms};
  }

  bool announce{false};
  bool discover{false};
  std::string mdns_service{"_medkit._tcp.local"};

  /// What this gateway presents as Authorization on connections it makes on
  /// its OWN behalf, rather than on behalf of a request it is serving. Empty
  /// for none.
  ///
  /// The fault-stream relay is the case that needs it: one connection per peer,
  /// opened when the first local client attaches and shared by every one after
  /// it. There is no single client whose token it could carry, and carrying the
  /// opener's would serve everybody else events fetched with those credentials
  /// and break when that one client's token expired. forward_auth is the wrong
  /// lever for it - that forwards an end user's token per request.
  std::string peer_auth_header;

  /// Forward the client's Authorization header to peer gateways.
  /// Default: false (safe default - prevents token leakage to untrusted peers).
  bool forward_auth{false};

  /// Require TLS (https://) for all peer URLs.
  /// When true, peers with http:// URLs are rejected (logged as ERROR and skipped).
  /// When false, http:// peers produce a WARN at startup about cleartext communication.
  bool require_tls{false};

  /// URL scheme for mDNS-discovered peer URLs ("http" or "https").
  /// Default: "http". Set to "https" when peers use TLS.
  std::string peer_scheme{"http"};

  /// Maximum number of peers that can be added via mDNS discovery.
  /// Prevents unbounded growth of the peer list from rogue mDNS announcements.
  /// Static peers do not count against this limit.
  /// Default: 50.
  size_t max_discovered_peers{50};

  /// How many names of peers found over mDNS are remembered, so that a peer
  /// that announces itself again gets its slot in the peer order back, and
  /// with it the IDs it held. Must be at least max_discovered_peers; the
  /// gateway node clamps it to max_discovered_peers-100000.
  /// Default: 1000.
  size_t max_discovered_peer_slots{1000};

  /// How long a peer added via mDNS discovery may stay unhealthy before it is
  /// removed; the declaration retained for it is removed with it. Static peers
  /// are never removed. A removed peer that announces itself again is added
  /// again, in the place it had before.
  /// Default: twice the 120 s TTL of the mDNS records a peer announces.
  int discovered_peer_expiry_ms{240000};

  struct PeerConfig {
    std::string url;
    std::string name;
  };
  std::vector<PeerConfig> peers;
};

/**
 * @brief Coordinator for peer aggregation
 *
 * Manages PeerClients, health monitoring, entity merging and fan-out
 * logic. Thread-safe: shared_mutex protects peers_ and the retained
 * declarations. Readers use shared lock, writers use exclusive lock.
 */
class AggregationManager {
 public:
  /**
   * @brief Result of fetching and merging entities from all healthy peers
   *
   * Contains merged entity vectors and a routing table mapping remote entity
   * IDs to the peer name that owns them.
   */
  struct MergedPeerResult {
    std::vector<Area> areas;
    std::vector<Component> components;
    std::vector<App> apps;
    std::vector<Function> functions;
    std::unordered_map<std::string, std::string> routing_table;
    /// Multi-peer leaf-Component collisions detected during merge. Surfaced
    /// to operators via /health.warnings; runtime falls back to last-writer
    /// for routing.
    std::vector<LeafCollisionWarning> leaf_warnings;
    /// Peer name -> the entities of that peer left out because their prefixed
    /// ID was taken. The peer keeps naming them; see PeerIdIndex.
    std::unordered_map<std::string, PeerDrops> drops;
  };

  /**
   * @brief Result of a fan-out GET across all healthy peers
   */
  struct FanOutResult {
    nlohmann::json merged_items;  ///< Merged "items" array from all peers
    /// Name of the peer that sent `merged_items[i]`, same order and length.
    ///
    /// A peer describes its own tree in its own names, and an id this gateway
    /// renamed on collision means something else here, so an item can only be
    /// re-addressed once the peer it came from is known. Merging the responses
    /// into one array without this loses that, and the attribution cannot be
    /// recovered afterwards from the item alone.
    std::vector<std::string> item_peers;
    /// The `x-medkit` object of the answer `merged_items[i]` came in, same
    /// order and length; null when that answer had none. It says what an item
    /// alone does not: which member a peer names as the owner of a parameter
    /// it lists bare (`x-medkit.parameters` of a configuration list).
    std::vector<std::shared_ptr<const nlohmann::json>> item_x_medkit;
    bool is_partial{false};                 ///< True if some peers failed
    std::vector<std::string> failed_peers;  ///< Names of peers that failed
    /// Why each peer in `failed_peers` failed, same peers, one entry each.
    ///
    /// A name on its own says a peer contributed nothing and nothing more. A
    /// peer that ran out of time, one that refused the connection, one that
    /// answered 500, a body over the size limit and unparseable JSON produce
    /// the same entry there, so a client cannot tell a busy subsystem from a
    /// dead one - which is the whole of what a partial answer is asked.
    std::vector<dto::PeerFailure> peer_failures;
    /// Peers that returned a complete items array, including an empty one.
    /// A peer without the requested grouping has no authority over its list.
    std::unordered_set<std::string> complete_collections;
  };

  /**
   * @brief Construct an AggregationManager from config
   *
   * Creates a PeerClient for each statically configured peer. Validates
   * TLS requirements and logs warnings for cleartext peer URLs.
   *
   * @param config Aggregation configuration
   * @param logger Optional logger for TLS warnings (pass nullptr to suppress)
   */
  explicit AggregationManager(const AggregationConfig & config, const log::Logger * logger = nullptr);

  /**
   * @brief Cancel every in-flight HTTP call to every peer.
   *
   * Calls ``PeerClient::shutdown()`` on every known peer (static + discovered).
   * Each peer stops its active ``httplib::Client`` instances so worker threads
   * blocked in cli.Get/Post return immediately with ``Error::Canceled`` instead
   * of waiting out the full peer read timeout. Idempotent; safe to call from
   * any thread. Called from ``GatewayNode::~GatewayNode`` before the REST
   * server stop so worker threads can drain promptly even under sanitizer
   * instrumentation, where the per-call read timeout otherwise exceeds the
   * launch_test SIGINT->SIGKILL grace window.
   */
  void shutdown();

  /// Get the number of known peers (static + discovered)
  size_t peer_count() const;

  /// Random id of this gateway process, put on `X-Medkit-Fan-Out-Visited`.
  ///
  /// Generated, not configured: peer names are what the aggregator calls a
  /// peer, so a gateway cannot recognise itself by one.
  const std::string & instance_id() const {
    return instance_id_;
  }

  /**
   * @brief Add a dynamically discovered peer
   *
   * Thread-safe. If a peer with the given name already exists, this is a no-op.
   * When no thread can start for the peer's client (the thread limit), the
   * peer is not added and a warning is logged; its next announcement retries.
   *
   * @param url Base URL of the peer
   * @param name Human-readable peer name
   */
  void add_discovered_peer(const std::string & url, const std::string & name);

  /**
   * @brief Remove a dynamically discovered peer by name, with its retained declaration
   *
   * Thread-safe. If no discovered peer has that name, this is a no-op.
   *
   * @param name Peer name to remove
   */
  void remove_discovered_peer(const std::string & name);

  /**
   * @brief Remove every discovered peer unhealthy for `discovered_peer_expiry_ms` or longer
   *
   * Thread-safe. Reads the health of the last check_all_health(): a peer is
   * counted unhealthy from the first call that finds it so, or from an earlier
   * failed read in fetch_and_merge_peer_entities() whose second health check
   * failed too. A call that finds it healthy resets the count. Static peers
   * are never removed.
   */
  void expire_discovered_peers();

  /**
   * @brief Check health of all peers
   *
   * Calls check_health() on each PeerClient.
   */
  void check_all_health();

  /**
   * @brief Get count of currently healthy peers
   * @return Number of peers that report healthy status
   */
  size_t healthy_peer_count() const;

  /// Name and base URL of every peer healthy at the last health check.
  ///
  /// `get_peer_status()` renders the same set as JSON for a client; this is the
  /// form a caller that has to open a connection needs, and it excludes the
  /// unhealthy peers that rendering deliberately includes.
  std::vector<PeerEndpoint> healthy_peer_endpoints() const;

  /// The Authorization value this gateway presents to peers on its own behalf.
  /// Empty when none is configured, in which case a peer that requires
  /// authentication refuses the relay.
  const std::string & peer_auth_header() const {
    return config_.peer_auth_header;
  }

  /**
   * @brief Fetch entities from all healthy peers, merge with local entities, and build routing table
   *
   * Snapshots peer shared_ptrs under lock, releases before network I/O. The
   * shared_ptr copies keep PeerClients alive even if remove_discovered_peer()
   * runs concurrently. Uses EntityMerger per-peer so that collision-prefixed
   * IDs are correctly tracked in the routing table.
   *
   * @param local_areas Local areas to merge with
   * @param local_components Local components to merge with
   * @param local_apps Local apps to merge with
   * @param local_functions Local functions to merge with
   * @param max_entities_per_peer Maximum total entities accepted from a single peer
   * @param logger Optional logger for warnings (pass nullptr to suppress)
   * @return MergedPeerResult with merged entity vectors and routing table
   */
  MergedPeerResult
  fetch_and_merge_peer_entities(const std::vector<Area> & local_areas, const std::vector<Component> & local_components,
                                const std::vector<App> & local_apps, const std::vector<Function> & local_functions,
                                size_t max_entities_per_peer = 10000, const log::Logger * logger = nullptr);

  /**
   * @brief Publish the latest leaf-collision warnings (replaces previous list).
   *
   * Warnings describe deployment-level anomalies where more than one peer
   * announced the same leaf Component ID. Exposed on /health.warnings so
   * operators can notice without tailing logs. Thread-safe.
   */
  void set_leaf_warnings(std::vector<LeafCollisionWarning> warnings);

  /**
   * @brief Snapshot the current leaf-collision warnings.
   * @return Copy of the warning list (may be empty). Thread-safe.
   */
  std::vector<LeafCollisionWarning> get_leaf_warnings() const;

  /**
   * @brief The peer a request for an entity this gateway holds is forwarded to.
   *
   * Read off the entity (`routed_to`, which the merge sets from the routing
   * table it builds), not off the routing table: a request decides from the
   * entity it looked up, so the decision comes from the same cache generation
   * as that entity, and an entity of another type, or a local one, that shares
   * a routed id is served here. Every caller that is about to forward a
   * request for an entity it looked up goes through this; the routing table
   * itself is keyed by id alone and is not published for lookups.
   *
   * @return Peer name, or std::nullopt when the entity is served locally
   */
  template <class Entity>
  std::optional<std::string> find_owning_peer(const Entity & entity) const {
    if (entity.routed_to.empty()) {
      return std::nullopt;
    }
    return entity.routed_to;
  }

  /**
   * @brief Get the URL for a known peer by name
   * @param peer_name Name of the peer
   * @return URL if found, empty string otherwise
   */
  std::string get_peer_url(const std::string & peer_name) const;

  /**
   * @brief Forward an HTTP request to a specific peer
   *
   * Finds the PeerClient by name and calls forward_request() with the
   * incoming path as given. If the peer is not found, sends a 502 error
   * response.
   *
   * @param peer_name Name of the target peer
   * @param req Incoming HTTP request to forward
   * @param res Outgoing HTTP response to populate
   */
  void forward_request(const std::string & peer_name, const httplib::Request & req, httplib::Response & res);

  /**
   * @brief Forward an HTTP request to a peer, addressing a path of the caller's
   *        choosing instead of the one the client sent.
   *
   * A request addressed to an entity that draws its resources from members is
   * not the request the owning gateway can answer: that gateway has no such
   * entity, only the member. The target path names the member's own route
   * there, so the peer answers a request about something it actually holds.
   *
   * `target_path` goes through the same SSRF guard as the incoming path,
   * because it is built from client-supplied ids, and is sent as given: it has
   * to name an entity this gateway renamed on collision by the id the peer
   * knows it by (see peer_entity_id). Query parameters and body come from
   * `req` unchanged.
   *
   * @param peer_name Name of the target peer
   * @param req Incoming HTTP request supplying method, headers, body and query
   * @param res Outgoing HTTP response to populate
   * @param target_path Absolute path to request on the peer, `/api/v1/...`
   */
  void forward_request(const std::string & peer_name, const httplib::Request & req, httplib::Response & res,
                       const std::string & target_path);

  /**
   * @brief Fan-out a GET request to healthy peers in parallel.
   *
   * Sends GET requests concurrently via std::async, merges the "items"
   * arrays from their responses. Returns partial results if some peers fail.
   *
   * @param path Request path (e.g., "/api/v1/components")
   * @param auth_header Authorization header value (empty to omit)
   * @param target_peers When non-null, only peers whose name is in this
   *        list AND are currently healthy are queried. A non-null but empty
   *        list means "no matching peers" and produces an empty result with
   *        no fan-out. When null (default), all healthy peers are queried,
   *        preserving the pre-filtering behavior for global endpoints.
   * @param extra_headers Sent on every peer request next to
   *        `X-Medkit-No-Fan-Out`. When they carry `X-Medkit-Fan-Out-Visited`,
   *        a peer whose instance id is on that path is not asked at all: its
   *        answer is already counted, and asking it would hold a worker on
   *        both sides until it answered empty. A peer that reports itself
   *        partial makes this result partial too, with its failed peers named
   *        `<peer>/<its peer>`.
   * A peer answering `404 entity-not-found` holds nothing by the id in
   * `path`: it contributes no items and is not a failed peer.
   * A peer this request targets that is marked unhealthy is not asked: it is
   * a failed peer, reason `unreachable`.
   * @return FanOutResult with merged items and failure info.
   */
  FanOutResult fan_out_get(const std::string & path, const std::string & auth_header,
                           const std::vector<std::string> * target_peers = nullptr,
                           const httplib::Headers & extra_headers = {});

  /**
   * @brief GET `path` from one peer and parse its JSON answer.
   *
   * Sent with `X-Medkit-No-Fan-Out`, so the peer answers from itself. For a
   * question this gateway asks a peer about one of its entities (what its
   * detail lists), not for relaying a client's request.
   * @param peer_name The peer to ask.
   * @param path The path on the peer, with the ids it knows the entities by.
   * @param auth_header Authorization value to present (empty to omit).
   */
  tl::expected<nlohmann::json, PeerError> get_json_from_peer(const std::string & peer_name, const std::string & path,
                                                             const std::string & auth_header) const;

  /**
   * @brief Get peer status for /health endpoint
   * @return JSON array of peer objects with name, url, status
   */
  nlohmann::json get_peer_status() const;

 private:
  AggregationConfig config_;
  log::Logger logger_;
  std::string instance_id_;
  /// Set by the first forward refused as a loop: that one is a warning, later ones are debug.
  std::atomic<bool> loop_warned_{false};
  size_t static_peer_count_{0};  ///< Number of statically configured peers (not subject to max_discovered_peers)
  /// Whether a peer whose picture could not be refreshed can still be reached.
  ///
  /// `available:false` is the answer to "can a request get there", so it is
  /// earned by a failed health check alone. A refresh that came back
  /// incomplete from a peer that is still answering says nothing about
  /// reachability - it says this gateway could not read the whole picture.
  enum class Reachability {
    kReachable,
    kUnreachable,
  };

  /// Record what `peer` declared, so it can be replayed while that peer
  /// cannot be described. Stored as the peer reported it; the unavailable
  /// marking belongs to the replay, which is where reachability is known.
  /// Nothing is stored once `peer` is no longer listed.
  ///
  /// Only ever called for a fetch that described the whole peer: a partial
  /// picture recorded here would overwrite the last complete one and outlive
  /// the cycle that failed to read it.
  void remember_declaration(const PeerClient & peer, const PeerEntities & entities);

  /// Start the expiry bound of `peer` at `since` if it is a discovered peer
  /// still listed and its bound has not started yet.
  void start_expiry_clock(const PeerClient & peer, std::chrono::steady_clock::time_point since);

  /// The retained declaration for `peer_name`, empty if none was ever recorded.
  /// Marked unavailable when `reachability` says the peer cannot be reached.
  PeerEntities replay_declaration(const std::string & peer_name, Reachability reachability) const;

  mutable std::shared_mutex mutex_;  // Declared before data it protects (destruction order)
  std::vector<std::shared_ptr<PeerClient>> peers_;
  /// Last known manifest-declared entities per peer name, replayed while that
  /// peer is not answering.
  ///
  /// A tree that changes shape because a link went down cannot be reasoned
  /// about: the same request gets a different answer depending on who happens
  /// to be reachable. What a peer DECLARED is a property of its configuration
  /// and does not stop being true when it stops replying, so it is retained -
  /// marked unavailable while the peer cannot be reached, and exactly as last
  /// read while it can. What a peer merely DISCOVERED at runtime is a property
  /// of a live graph this gateway can no longer observe, so it is allowed to
  /// disappear.
  std::unordered_map<std::string, PeerEntities> retained_peer_entities_;
  /// Discovered peer name -> when a refresh first found it unhealthy, at the
  /// expiry pass or at the health check after a failed read. Erased once it is
  /// healthy again or removed.
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> discovered_unhealthy_since_;
  /// Discovered peer name -> its slot: the place it was first added in, which
  /// add_discovered_peer orders the discovered peers by. Holds at most
  /// max_discovered_peer_slots names, a listed peer's name always.
  std::unordered_map<std::string, size_t> discovered_place_;
  /// The same slots by place, each naming its key in discovered_place_.
  std::map<size_t, const std::string *> discovered_place_order_;
  /// The place the next new name takes. It only grows, so a new name is never
  /// placed ahead of a listed peer.
  size_t next_discovered_place_{0};
  /// Keys of the entity-id and leaf collisions the last merge pass met, so each
  /// is logged once until it goes away. Own lock: written only by the merge pass.
  std::mutex logged_collisions_mutex_;
  std::unordered_set<std::string> logged_collisions_;
  std::vector<LeafCollisionWarning> leaf_warnings_;

  /**
   * @brief Find a peer by name (caller must hold lock)
   * @param name Peer name to search for
   * @return Raw pointer to PeerClient, or nullptr if not found
   */
  PeerClient * find_peer(const std::string & name) const;

  /**
   * @brief Find a peer by name and return a shared_ptr (caller must hold lock)
   *
   * Returns a shared_ptr copy that keeps the PeerClient alive after the caller
   * releases the lock, enabling lock-free network I/O.
   *
   * @param name Peer name to search for
   * @return shared_ptr to PeerClient, or nullptr if not found
   */
  std::shared_ptr<PeerClient> find_peer_shared(const std::string & name) const;

  /// Remove the discovered peer `name` with its retained declaration (caller
  /// must hold the lock exclusively). True if one was removed.
  bool erase_discovered_peer(const std::string & name);

  /// Free the newest slot no listed peer holds, if there is one (caller must
  /// hold the lock exclusively).
  void forget_newest_unlisted_place();
};

}  // namespace ros2_medkit_gateway
