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

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"

#include <algorithm>
#include <chrono>
#include <future>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <arpa/inet.h>
#include <netdb.h>

#include "ros2_medkit_gateway/core/aggregation/entity_merger.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"
#include "ros2_medkit_gateway/core/entity_validation.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/fan_out_helpers.hpp"

namespace ros2_medkit_gateway {

namespace {

/// The most entries one peer's partial answer adds to a fan-out's
/// failed_peers: the peers that peer could not reach itself. The list comes
/// from a body the peer writes, so without this bound only the size limit on
/// that body would limit the entries, and the answer built from them.
constexpr size_t kMaxNestedPeerFailures = 1024;

/// The longest failed-peer name read from a peer's partial answer. A longer
/// one is not listed, and the answer stays partial.
constexpr size_t kMaxNestedPeerNameLength = 1024;

/// The longest reason read from a peer's `peer_failures`. The reasons a
/// gateway gives are short words (peer_failure_reason); a longer one is read
/// as `unreachable`, what a peer that gives no reason means.
constexpr size_t kMaxNestedPeerReasonLength = 64;

/// The most bytes of names and reasons one peer's partial answer adds to a
/// fan-out. Each entry copies its reason, so without it a peer naming the
/// same failed peer many times with one long reason multiplies its body.
constexpr size_t kMaxNestedPeerFailureBytes = 64 * 1024;

std::string make_instance_id() {
  static constexpr char kHex[] = "0123456789abcdef";
  std::random_device rd;
  std::uniform_int_distribution<int> digit(0, 15);
  std::string id(32, '0');
  for (auto & c : id) {
    c = kHex[digit(rd)];
  }
  return id;
}

/**
 * @brief Extract the host portion from a URL
 *
 * Handles both regular hosts and IPv6 bracket notation.
 * Returns empty string if the URL cannot be parsed.
 */
std::string extract_host(const std::string & url) {
  // Find the start of the host (after "://")
  auto scheme_end = url.find("://");
  if (scheme_end == std::string::npos) {
    return "";
  }
  size_t host_start = scheme_end + 3;
  if (host_start >= url.size()) {
    return "";
  }

  // IPv6 bracket notation: [::1] or [fe80::1%eth0]
  if (url[host_start] == '[') {
    auto bracket_end = url.find(']', host_start);
    if (bracket_end == std::string::npos) {
      return "";
    }
    return url.substr(host_start + 1, bracket_end - host_start - 1);
  }

  // Regular host: find end at ':', '/', or end of string
  size_t host_end = url.find_first_of(":/", host_start);
  if (host_end == std::string::npos) {
    host_end = url.size();
  }
  return url.substr(host_start, host_end - host_start);
}

/**
 * @brief Check if a resolved address is loopback, link-local, or unspecified
 *
 * Returns true if the address should be blocked for mDNS-discovered peers.
 */
bool is_blocked_address(const struct sockaddr * addr) {
  if (addr->sa_family == AF_INET) {
    const auto * sin = reinterpret_cast<const struct sockaddr_in *>(addr);
    uint32_t ip = ntohl(sin->sin_addr.s_addr);
    // 127.0.0.0/8 - loopback
    if ((ip >> 24) == 127) {
      return true;
    }
    // 0.0.0.0 - unspecified (binds all interfaces, self-referential)
    if (ip == 0) {
      return true;
    }
    // 169.254.0.0/16 - link-local (includes cloud metadata 169.254.169.254)
    if ((ip >> 16) == 0xA9FE) {
      return true;
    }
    return false;
  }

  if (addr->sa_family == AF_INET6) {
    const auto * sin6 = reinterpret_cast<const struct sockaddr_in6 *>(addr);
    // ::1 - IPv6 loopback
    if (IN6_IS_ADDR_LOOPBACK(&sin6->sin6_addr)) {
      return true;
    }
    // :: - IPv6 unspecified
    if (IN6_IS_ADDR_UNSPECIFIED(&sin6->sin6_addr)) {
      return true;
    }
    // fe80::/10 - IPv6 link-local
    if (IN6_IS_ADDR_LINKLOCAL(&sin6->sin6_addr)) {
      return true;
    }
    // ::ffff:127.x.x.x - IPv4-mapped loopback
    // ::ffff:0.0.0.0 - IPv4-mapped unspecified
    // ::ffff:169.254.x.x - IPv4-mapped link-local
    if (IN6_IS_ADDR_V4MAPPED(&sin6->sin6_addr)) {
      const auto * bytes = sin6->sin6_addr.s6_addr;
      // Last 4 bytes are the IPv4 address
      uint32_t ip = (static_cast<uint32_t>(bytes[12]) << 24) | (static_cast<uint32_t>(bytes[13]) << 16) |
                    (static_cast<uint32_t>(bytes[14]) << 8) | static_cast<uint32_t>(bytes[15]);
      if ((ip >> 24) == 127 || ip == 0 || (ip >> 16) == 0xA9FE) {
        return true;
      }
    }
    return false;
  }

  // Unknown address family - block by default
  return true;
}

/**
 * @brief Validate a peer URL discovered via mDNS
 *
 * Rejects URLs that don't use HTTP(S), point to cloud metadata endpoints,
 * or resolve to loopback/link-local/unspecified addresses. Uses getaddrinfo()
 * to resolve the host, which catches IPv4-mapped IPv6 loopback (::ffff:127.0.0.1),
 * expanded IPv6 loopback (0:0:0:0:0:0:0:1), 0.0.0.0, [::], and other bypass
 * variants that substring matching would miss.
 *
 * Known TOCTOU: DNS is resolved here at validation time, but PeerClient resolves
 * again when connecting. A DNS rebinding attack could pass validation with a safe
 * IP and then resolve to a blocked IP on connection. Mitigation: the 2s read
 * timeout on PeerClient limits exposure, and IP pinning would break legitimate
 * DNS failover scenarios. This is inherent to DNS-based validation.
 */
bool is_valid_peer_url(const std::string & url) {
  // Must start with http:// or https://
  if (url.rfind("http://", 0) != 0 && url.rfind("https://", 0) != 0) {
    return false;
  }

  // Block well-known cloud metadata hostnames regardless of resolution
  if (url.find("metadata.google") != std::string::npos) {
    return false;
  }

  std::string host = extract_host(url);
  if (host.empty()) {
    return false;
  }

  // Resolve the host to check the actual address
  struct addrinfo hints {};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_NUMERICHOST;  // Try numeric first (fast, no DNS)

  struct addrinfo * result = nullptr;
  int ret = getaddrinfo(host.c_str(), nullptr, &hints, &result);

  if (ret != 0) {
    // Not a numeric address - try DNS resolution
    hints.ai_flags = 0;
    ret = getaddrinfo(host.c_str(), nullptr, &hints, &result);
    if (ret != 0) {
      // Cannot resolve - reject
      return false;
    }
  }

  // Check all resolved addresses - block if ANY resolves to a blocked range
  bool blocked = false;
  for (struct addrinfo * rp = result; rp != nullptr; rp = rp->ai_next) {
    if (is_blocked_address(rp->ai_addr)) {
      blocked = true;
      break;
    }
  }

  freeaddrinfo(result);
  return !blocked;
}

}  // namespace

AggregationManager::AggregationManager(const AggregationConfig & config, const log::Logger * logger)
  : config_(config), logger_(logger ? *logger : log::Logger("aggregation_manager")), instance_id_(make_instance_id()) {
  for (const auto & peer_cfg : config_.peers) {
    // Validate scheme for static peers (http/https only).
    // Unlike mDNS peers, loopback addresses are valid for static config
    // (e.g., testing or same-host deployments).
    if (peer_cfg.url.rfind("http://", 0) != 0 && peer_cfg.url.rfind("https://", 0) != 0) {
      continue;
    }

    // TLS enforcement: reject http:// peers when require_tls is true,
    // warn about cleartext when require_tls is false.
    if (peer_cfg.url.rfind("http://", 0) == 0) {
      if (config_.require_tls) {
        if (logger) {
          MEDKIT_LOG_ERROR(*logger,
                           "Aggregation: skipping peer '%s' at %s - require_tls is enabled but URL uses http://",
                           peer_cfg.name.c_str(), peer_cfg.url.c_str());
        }
        continue;
      }
      if (logger) {
        MEDKIT_LOG_WARN(*logger, "Aggregation: peer '%s' at %s uses cleartext HTTP - consider using HTTPS",
                        peer_cfg.name.c_str(), peer_cfg.url.c_str());
      }
    }

    // The name is the prefix of a colliding entity's ID, so it has to be a valid ID segment.
    if (const auto valid = validate_entity_id(peer_cfg.name); !valid) {
      MEDKIT_LOG_WARN(logger_,
                      "Aggregation: peer name '%s' is not a valid entity ID (%s). Entities of this peer whose ID "
                      "collides cannot be served; use only A-Z, a-z, 0-9, '_' and '-'",
                      peer_cfg.name.c_str(), valid.error().c_str());
    }

    peers_.push_back(std::make_shared<PeerClient>(peer_cfg.url, peer_cfg.name, config_.peer_timeouts(),
                                                  config_.forward_auth, config_.peer_auth_header));
  }
  static_peer_count_ = peers_.size();
}

size_t AggregationManager::peer_count() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return peers_.size();
}

void AggregationManager::shutdown() {
  // Snapshot the peer list under the shared mutex so we do not hold it
  // while each peer's PeerClient::shutdown() iterates its active-client
  // set. Holding the aggregation mutex through that path could deadlock
  // with add/remove_discovered_peer calls still racing through.
  std::vector<std::shared_ptr<PeerClient>> peers_snapshot;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    peers_snapshot.reserve(peers_.size());
    for (auto & peer : peers_) {
      peers_snapshot.push_back(peer);
    }
  }
  for (auto & peer : peers_snapshot) {
    peer->shutdown();
  }
}

void AggregationManager::add_discovered_peer(const std::string & url, const std::string & name) {
  // Validate mDNS-discovered peer URLs (static config peers bypass this check)
  if (!is_valid_peer_url(url)) {
    return;
  }

  // TLS enforcement for discovered peers
  if (url.rfind("http://", 0) == 0 && config_.require_tls) {
    return;
  }

  std::unique_lock<std::shared_mutex> lock(mutex_);

  // Do not add if a peer with this name already exists
  if (find_peer(name) != nullptr) {
    return;
  }

  // Enforce max_discovered_peers limit (static peers do not count)
  size_t discovered_count = peers_.size() - static_peer_count_;
  if (discovered_count >= config_.max_discovered_peers) {
    MEDKIT_LOG_WARN(logger_,
                    "Aggregation: max_discovered_peers limit (%zu) reached, "
                    "rejecting peer '%s' at %s",
                    config_.max_discovered_peers, name.c_str(), url.c_str());
    return;
  }

  // A discovered peer takes the place it was first added in, also after an
  // expiry or a goodbye removed it: the peer order decides which peer keeps a
  // colliding bare ID, and a peer that comes back keeps the IDs it held. With
  // every slot taken a new name takes the newest slot no listed peer holds, so
  // the names seen first keep theirs whatever names the link announces later.
  auto placed = discovered_place_.find(name);
  if (placed == discovered_place_.end()) {
    if (discovered_place_.size() >= config_.max_discovered_peer_slots) {
      forget_newest_unlisted_place();
    }
    placed = discovered_place_.emplace(name, next_discovered_place_++).first;
    discovered_place_order_.emplace(placed->second, &placed->first);
  }
  const size_t place = placed->second;
  const auto position = std::find_if(peers_.begin() + static_cast<ptrdiff_t>(static_peer_count_), peers_.end(),
                                     [this, place](const std::shared_ptr<PeerClient> & peer) {
                                       return discovered_place_.at(peer->name()) > place;
                                     });

  // A DISCOVERED peer gets no credential. peer_auth_header is presented to
  // peers the operator named in the configuration; a peer that announced
  // itself over mDNS is not one of those, and handing it this gateway's
  // credential is the leak forward_auth already refuses to risk. A discovered
  // peer that requires authentication therefore stays unreachable, which is
  // the safe way round.
  std::shared_ptr<PeerClient> peer;
  try {
    peer = std::make_shared<PeerClient>(url, name, config_.peer_timeouts(), config_.forward_auth, "");
  } catch (const std::system_error & e) {
    // The client's reaper thread could not start. This runs on the mDNS browse
    // thread, where an escaping exception ends the gateway.
    MEDKIT_LOG_WARN(logger_,
                    "Aggregation: discovered peer '%s' at %s not added - no thread could start for its client "
                    "(%s); its next announcement tries again",
                    name.c_str(), url.c_str(), e.what());
    return;
  }
  peers_.insert(position, std::move(peer));
}

void AggregationManager::remove_discovered_peer(const std::string & name) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  erase_discovered_peer(name);
}

bool AggregationManager::erase_discovered_peer(const std::string & name) {
  // Only iterate discovered peers [static_peer_count_, end) to protect
  // static peers from removal by mDNS goodbye messages or other dynamic events.
  // A name that matches no discovered peer removes nothing, a static peer's
  // retained declaration included.
  auto discovered_begin = peers_.begin() + static_cast<ptrdiff_t>(static_peer_count_);
  auto it = std::remove_if(discovered_begin, peers_.end(), [&name](const std::shared_ptr<PeerClient> & peer) {
    return peer->name() == name;
  });
  if (it == peers_.end()) {
    return false;
  }
  peers_.erase(it, peers_.end());
  retained_peer_entities_.erase(name);
  discovered_unhealthy_since_.erase(name);
  return true;
}

void AggregationManager::forget_newest_unlisted_place() {
  std::unordered_set<std::string_view> listed;
  for (size_t i = static_peer_count_; i < peers_.size(); ++i) {
    listed.insert(peers_[i]->name());
  }
  // At most max_discovered_peers listed names are passed over.
  for (auto it = discovered_place_order_.rbegin(); it != discovered_place_order_.rend(); ++it) {
    if (listed.count(*it->second) == 0) {
      const auto victim = discovered_place_.find(*it->second);
      discovered_place_order_.erase(std::next(it).base());
      discovered_place_.erase(victim);
      return;
    }
  }
}

void AggregationManager::expire_discovered_peers() {
  const auto now = std::chrono::steady_clock::now();
  const auto bound = std::chrono::milliseconds(config_.discovered_peer_expiry_ms);
  std::unique_lock<std::shared_mutex> lock(mutex_);
  std::vector<std::string> expired;
  for (size_t i = static_peer_count_; i < peers_.size(); ++i) {
    const auto & peer = peers_[i];
    if (peer->is_healthy()) {
      discovered_unhealthy_since_.erase(peer->name());
      continue;
    }
    const auto since = discovered_unhealthy_since_.try_emplace(peer->name(), now).first->second;
    if (now - since >= bound) {
      expired.push_back(peer->name());
    }
  }
  for (const auto & name : expired) {
    if (erase_discovered_peer(name)) {
      MEDKIT_LOG_WARN(logger_,
                      "Aggregation: discovered peer '%s' unhealthy for %d ms or more, removed with its retained "
                      "declaration",
                      name.c_str(), config_.discovered_peer_expiry_ms);
    }
  }
}

void AggregationManager::check_all_health() {
  // Snapshot shared_ptrs under lock, then release before I/O.
  // shared_ptr copies keep PeerClients alive even if remove_discovered_peer()
  // erases them from peers_ during health checks.
  std::vector<std::shared_ptr<PeerClient>> snapshot;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    snapshot.reserve(peers_.size());
    for (const auto & peer : peers_) {
      snapshot.push_back(peer);
    }
  }

  // Health checks run in parallel via std::async to reduce worst-case latency
  // from N * timeout_ms (sequential) to just timeout_ms (parallel).
  std::vector<std::future<void>> futures;
  futures.reserve(snapshot.size());
  for (auto & peer : snapshot) {
    futures.push_back(std::async(std::launch::async, [peer]() {
      peer->check_health();
    }));
  }
  for (auto & f : futures) {
    f.get();
  }
}

size_t AggregationManager::healthy_peer_count() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);

  size_t count = 0;
  for (const auto & peer : peers_) {
    if (peer->is_healthy()) {
      ++count;
    }
  }
  return count;
}

namespace {

/// True for an entity a peer said it had DECLARED, rather than discovered from
/// its live ROS graph. Only a declaration outlives the link that reported it:
/// runtime discovery describes a graph this gateway can no longer observe once
/// the peer stops answering, so it is not ours to keep asserting.
template <class Entity>
bool is_declared(const Entity & entity) {
  return entity.declared_source == "manifest";
}

/// A replayed declaration describes what sits behind a link that is down, so
/// every entity of it is marked: the tree shows it and says it cannot be
/// reached. A grouping entity a live gateway also contributes is available
/// again once merged (EntityMerger keeps any contributor's availability).
void mark_unreachable(Area & area) {
  area.available = false;
}
void mark_unreachable(Function & function) {
  function.available = false;
}
void mark_unreachable(App & app) {
  app.available = false;
  // A retained App is not observably running: the graph it was bound to is on
  // the other side of a link that is down. `is_online` is the field every
  // consumer already reads for that, so it carries the news rather than a
  // second flag they would each have to learn.
  app.is_online = false;
}
void mark_unreachable(Component & component) {
  component.available = false;
}

/// The declared entities of `src`, as the peer reported them.
template <class Entity>
std::vector<Entity> declared_only(const std::vector<Entity> & src) {
  std::vector<Entity> kept;
  for (const auto & entity : src) {
    if (is_declared(entity)) {
      kept.push_back(entity);
    }
  }
  return kept;
}

/// Mark every addressable entity of a replayed declaration unreachable.
///
/// The marking is one-way: it only ever sets the flag false, never back to
/// true. So an entity a peer itself reported as unreachable keeps that from its
/// own account, and where the marking does apply over a peer's `available` it
/// is because the peer stopped answering - which is the stronger statement,
/// since everything it holds sits behind the link that is down.
template <class Entity>
void mark_all_unreachable(std::vector<Entity> & entities) {
  for (auto & entity : entities) {
    mark_unreachable(entity);
  }
}

/// `parts` joined into one string, built in a single pass.
std::string concat(std::initializer_list<std::string_view> parts) {
  size_t size = 0;
  for (auto part : parts) {
    size += part.size();
  }
  std::string out;
  out.reserve(size);
  for (auto part : parts) {
    out += part;
  }
  return out;
}

}  // namespace

void AggregationManager::remember_declaration(const PeerClient & peer, const PeerEntities & entities) {
  PeerEntities declared;
  declared.areas = declared_only(entities.areas);
  declared.components = declared_only(entities.components);
  declared.apps = declared_only(entities.apps);
  declared.functions = declared_only(entities.functions);

  std::unique_lock<std::shared_mutex> lock(mutex_);
  // A peer removed while it was being read has had its declaration erased; a
  // peer added since under the same name is another PeerClient.
  if (find_peer(peer.name()) != &peer) {
    return;
  }
  retained_peer_entities_[peer.name()] = std::move(declared);
}

void AggregationManager::start_expiry_clock(const PeerClient & peer, std::chrono::steady_clock::time_point since) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  for (size_t i = static_peer_count_; i < peers_.size(); ++i) {
    if (peers_[i].get() == &peer) {
      discovered_unhealthy_since_.try_emplace(peer.name(), since);
      return;
    }
  }
}

PeerEntities AggregationManager::replay_declaration(const std::string & peer_name, Reachability reachability) const {
  PeerEntities replayed;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    auto it = retained_peer_entities_.find(peer_name);
    if (it == retained_peer_entities_.end()) {
      return replayed;
    }
    replayed = it->second;
  }

  if (reachability == Reachability::kUnreachable) {
    mark_all_unreachable(replayed.areas);
    mark_all_unreachable(replayed.components);
    mark_all_unreachable(replayed.apps);
    mark_all_unreachable(replayed.functions);
  }
  return replayed;
}

AggregationManager::MergedPeerResult AggregationManager::fetch_and_merge_peer_entities(
    const std::vector<Area> & local_areas, const std::vector<Component> & local_components,
    const std::vector<App> & local_apps, const std::vector<Function> & local_functions, size_t max_entities_per_peer,
    const log::Logger * logger) {
  MergedPeerResult merged;
  merged.areas = local_areas;
  merged.components = local_components;
  merged.apps = local_apps;
  merged.functions = local_functions;

  // Seed aggregation provenance: every locally-sourced entity contributes
  // "local" to its own contributors list. EntityMerger will append
  // "peer:<name>" entries as peer contributions are folded in.
  auto seed_local = [](auto & entities) {
    for (auto & e : entities) {
      if (e.contributors.empty()) {
        e.contributors.emplace_back("local");
      }
    }
  };
  seed_local(merged.areas);
  seed_local(merged.components);
  seed_local(merged.apps);
  seed_local(merged.functions);

  // Snapshot healthy peers under lock, release before network I/O.
  // shared_ptr copies keep PeerClients alive even if remove_discovered_peer()
  // erases them from peers_ concurrently.
  std::vector<std::shared_ptr<PeerClient>> snapshot;

  // A peer this cycle could not describe, and whether it can still be reached.
  struct UnreadPeer {
    std::string name;
    Reachability reachability{Reachability::kUnreachable};
    std::string reason;
  };
  std::vector<UnreadPeer> unread_peers;
  // Position of each peer in the configured order.
  std::unordered_map<std::string, size_t> peer_order;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    for (const auto & peer : peers_) {
      peer_order.emplace(peer->name(), peer_order.size());
      if (peer->is_healthy()) {
        snapshot.push_back(peer);
      } else {
        unread_peers.push_back({peer->name(), Reachability::kUnreachable, "not answering"});
      }
    }
  }

  // Per-peer fetch result collected by each async task
  struct PeerFetchResult {
    std::string peer_name;
    bool success{false};
    std::string error;
    /// Reachability as of the health check taken after a failed fetch, which is
    /// what separates a peer that died mid-refresh from one that is answering
    /// but could not be read in full.
    Reachability reachability{Reachability::kReachable};
    /// When the health check after a failed fetch ran.
    std::chrono::steady_clock::time_point rechecked_at;
    /// The peer read, held so its identity stays its own until the result is recorded.
    std::shared_ptr<PeerClient> client;
    PeerEntities entities;
  };

  // Fan out fetch_entities() in parallel via std::async to reduce worst-case
  // latency from N * timeout_ms (sequential) to just timeout_ms (parallel).
  std::vector<std::future<PeerFetchResult>> futures;
  futures.reserve(snapshot.size());
  for (auto & peer : snapshot) {
    futures.push_back(std::async(std::launch::async, [peer, max_entities_per_peer]() {
      PeerFetchResult pfr;
      pfr.peer_name = peer->name();
      pfr.client = peer;

      // Re-checking health only on the failure path answers the one question the
      // caller needs and costs nothing on the path that succeeded: the flag from
      // before the fetch cannot tell a peer that has since died from one that is
      // still there and merely could not be read.
      auto fetch_failed = [&pfr, &peer](std::string reason) {
        pfr.success = false;
        pfr.error = std::move(reason);
        peer->check_health();
        pfr.reachability = peer->is_healthy() ? Reachability::kReachable : Reachability::kUnreachable;
        pfr.rechecked_at = std::chrono::steady_clock::now();
        return pfr;
      };

      auto result = peer->fetch_entities();
      if (!result.has_value()) {
        return fetch_failed(result.error());
      }

      size_t total = result->areas.size() + result->components.size() + result->apps.size() + result->functions.size();
      if (total > max_entities_per_peer) {
        return fetch_failed("returned " + std::to_string(total) + " entities (max " +
                            std::to_string(max_entities_per_peer) + "), skipping");
      }

      pfr.success = true;
      pfr.entities = std::move(result.value());
      return pfr;
    }));
  }

  // Per-peer Component IDs each peer claimed, fed into classify_component_routing
  // after the loop so that hierarchical-vs-leaf classification sees the full
  // merged Component set (including subcomponents from other peers).
  std::vector<PeerClaim> peer_component_claims;

  // Collect results and merge sequentially (merge order must be deterministic)
  std::vector<PeerFetchResult> to_merge;
  to_merge.reserve(futures.size() + unread_peers.size());
  for (auto & f : futures) {
    auto pfr = f.get();
    if (!pfr.success) {
      // The last complete declaration is not replaced by a picture with holes
      // in it: `remember_declaration` overwrites, so recording a partial fetch
      // would outlive the cycle that failed and be replayed as the peer's own
      // account of itself.
      if (logger) {
        MEDKIT_LOG_WARN(*logger, "Failed to fetch entities from peer '%s': %s", pfr.peer_name.c_str(),
                        pfr.error.c_str());
      }
      unread_peers.push_back({pfr.peer_name, pfr.reachability,
                              pfr.reachability == Reachability::kReachable ? "refresh incomplete" : "not answering"});
      // Found unhealthy after the expiry pass of this refresh ran: its bound
      // starts now, as it would have at that pass's health check.
      if (pfr.reachability == Reachability::kUnreachable) {
        start_expiry_clock(*pfr.client, pfr.rechecked_at);
      }
      continue;
    }
    if (logger && !pfr.entities.absent_routes.empty()) {
      std::string routes;
      for (const auto & route : pfr.entities.absent_routes) {
        routes += routes.empty() ? route : ", " + route;
      }
      MEDKIT_LOG_WARN(*logger, "Peer '%s' does not expose %s; aggregating without the members those routes carry",
                      pfr.peer_name.c_str(), routes.c_str());
    }
    remember_declaration(*pfr.client, pfr.entities);
    to_merge.push_back(std::move(pfr));
  }

  // A peer this cycle could not describe still contributes what it declared.
  // Merged after the peers that did answer. The ID an entity is served under
  // does not depend on that order: see `reserved` below. A Component a live
  // peer serves stays routed to it (EntityMerger::set_replay). A peer that can
  // still be reached is replayed before one that cannot, so an entity both
  // declare is routed to the reachable one.
  std::stable_partition(unread_peers.begin(), unread_peers.end(), [](const UnreadPeer & peer) {
    return peer.reachability == Reachability::kReachable;
  });
  std::unordered_set<std::string> silent_replays;
  for (const auto & peer : unread_peers) {
    auto retained = replay_declaration(peer.name, peer.reachability);
    if (retained.areas.empty() && retained.components.empty() && retained.apps.empty() && retained.functions.empty()) {
      continue;
    }
    if (logger) {
      const size_t count =
          retained.areas.size() + retained.components.size() + retained.apps.size() + retained.functions.size();
      if (peer.reachability == Reachability::kUnreachable) {
        MEDKIT_LOG_INFO(*logger, "Peer '%s' %s; retaining %zu declared entities as unavailable", peer.name.c_str(),
                        peer.reason.c_str(), count);
      } else {
        MEDKIT_LOG_WARN(*logger, "Peer '%s' %s; it is still reachable, so its %zu declared entities stand as last read",
                        peer.name.c_str(), peer.reason.c_str(), count);
      }
    }
    PeerFetchResult replayed;
    replayed.peer_name = peer.name;
    replayed.success = true;
    replayed.entities = std::move(retained);
    to_merge.push_back(std::move(replayed));
    if (peer.reachability == Reachability::kUnreachable) {
      silent_replays.insert(peer.name);
    }
  }

  // The peers whose entities this refresh can reach: a retained declaration of
  // a silent peer yields a Component one of them contributes (EntityMerger::set_replay).
  std::unordered_set<std::string> live_sources;
  for (const auto & pfr : to_merge) {
    if (silent_replays.count(pfr.peer_name) == 0u) {
      live_sources.insert("peer:" + pfr.peer_name);
    }
  }

  // Every collision met this pass: a stable key and the line that reports it.
  std::vector<std::pair<std::string, std::string>> collisions;

  auto order_of = [&peer_order](const std::string & name) {
    auto it = peer_order.find(name);
    return it != peer_order.end() ? it->second : peer_order.size();
  };

  // The IDs each merge entry adds to the merged set when the entries are merged
  // in configured order: bare or prefixed, with their type. An ID it merges into
  // is not among them; the local side or an earlier peer adds it. Computed only
  // when an entry is merged before one configured earlier.
  std::vector<EntityMerger::LocalIds> served_ids(to_merge.size());
  bool out_of_order = false;
  for (size_t i = 1; i < to_merge.size() && !out_of_order; ++i) {
    out_of_order = order_of(to_merge[i].peer_name) < order_of(to_merge[i - 1].peer_name);
  }
  if (out_of_order) {
    std::vector<size_t> configured(to_merge.size());
    for (size_t i = 0; i < configured.size(); ++i) {
      configured[i] = i;
    }
    std::stable_sort(configured.begin(), configured.end(), [&](size_t lhs, size_t rhs) {
      return order_of(to_merge[lhs].peer_name) < order_of(to_merge[rhs].peer_name);
    });
    auto areas = local_areas;
    auto components = local_components;
    auto apps = local_apps;
    auto functions = local_functions;
    auto added = [](const std::unordered_set<std::string> & old_ids, const std::unordered_set<std::string> & new_ids,
                    std::unordered_set<std::string> & out) {
      for (const auto & id : new_ids) {
        if (old_ids.count(id) == 0u) {
          out.insert(id);
        }
      }
    };
    auto before = EntityMerger::collect_ids(areas, components, apps, functions);
    for (auto index : configured) {
      const auto & entities = to_merge[index].entities;
      EntityMerger merger(
          to_merge[index].peer_name, before,
          EntityMerger::collect_ids(entities.areas, entities.components, entities.apps, entities.functions));
      areas = merger.merge_areas(areas, entities.areas);
      components = merger.merge_components(components, entities.components);
      apps = merger.merge_apps(apps, entities.apps);
      functions = merger.merge_functions(functions, entities.functions);
      auto after = EntityMerger::collect_ids(areas, components, apps, functions);
      auto & served = served_ids[index];
      added(before.areas, after.areas, served.areas);
      added(before.components, after.components, served.components);
      added(before.apps, after.apps, served.apps);
      added(before.functions, after.functions, served.functions);
      added(before.generated, after.generated, served.generated);
      before = std::move(after);
    }
  }

  for (size_t merge_index = 0; merge_index < to_merge.size(); ++merge_index) {
    auto & pfr = to_merge[merge_index];
    // Every entity keeps the ID the configured order gives it, even while a peer
    // configured earlier is merged after this one because it was not read this
    // pass: the IDs that peer's entities are served under are reserved here.
    EntityMerger::LocalIds reserved;
    for (size_t later = merge_index + 1; later < to_merge.size(); ++later) {
      if (order_of(to_merge[later].peer_name) < order_of(pfr.peer_name)) {
        const auto & ids = served_ids[later];
        reserved.areas.insert(ids.areas.begin(), ids.areas.end());
        reserved.components.insert(ids.components.begin(), ids.components.end());
        reserved.apps.insert(ids.apps.begin(), ids.apps.end());
        reserved.functions.insert(ids.functions.begin(), ids.functions.end());
        reserved.generated.insert(ids.generated.begin(), ids.generated.end());
      }
    }
    // Every ID already in the merged set, whatever its type, before this peer is
    // folded in. The merger keeps the peer's entities out of those IDs unless the
    // two are the same entity merged by design. The peer's own IDs are passed too,
    // so an ID generated for one of its entities is never one it declares.
    EntityMerger merger(pfr.peer_name,
                        EntityMerger::collect_ids(merged.areas, merged.components, merged.apps, merged.functions),
                        EntityMerger::collect_ids(pfr.entities.areas, pfr.entities.components, pfr.entities.apps,
                                                  pfr.entities.functions));
    merger.reserve_ids(std::move(reserved));
    if (silent_replays.count(pfr.peer_name) > 0u) {
      merger.set_replay(live_sources);
    }
    // Areas, then Components, then Apps, then Functions: each step reads the
    // renames of the ones before it to keep the peer's references pointing at
    // the IDs its entities are served under.
    merged.areas = merger.merge_areas(merged.areas, pfr.entities.areas);
    merged.components = merger.merge_components(merged.components, pfr.entities.components);
    merged.apps = merger.merge_apps(merged.apps, pfr.entities.apps);
    merged.functions = merger.merge_functions(merged.functions, pfr.entities.functions);

    // The Components this peer claims, by the IDs they are served under, so the
    // classification below routes a prefixed Component under its prefixed ID.
    PeerClaim claim;
    claim.peer_name = pfr.peer_name;
    const auto & renamed_components = merger.get_renames().components;
    for (const auto & c : pfr.entities.components) {
      auto renamed = renamed_components.find(c.id);
      const std::string & served_id = renamed != renamed_components.end() ? renamed->second : c.id;
      if (merger.get_routing_table().count(served_id) > 0u) {
        claim.claimed_entity_ids.insert(served_id);
      }
    }
    peer_component_claims.push_back(std::move(claim));

    for (const auto & [id, name] : merger.get_routing_table()) {
      merged.routing_table[id] = name;
    }
    // Collision-prefixed and dropped entities, logged to help operators
    // diagnose naming conflicts - once each, see `collisions` below.
    const auto & renames = merger.get_renames();
    const std::pair<const char *, const std::unordered_map<std::string, std::string> *> renamed_by_type[] = {
        {"Area", &renames.areas},
        {"Component", &renames.components},
        {"App", &renames.apps},
        {"Function", &renames.functions}};
    for (const auto & [type_name, renamed] : renamed_by_type) {
      for (const auto & [original_id, served_id] : *renamed) {
        collisions.emplace_back(concat({pfr.peer_name, "\n", type_name, "\n", original_id}),
                                concat({"Entity ID collision: ", type_name, " '", original_id, "' from peer '",
                                        pfr.peer_name, "' prefixed to '", served_id, "'"}));
      }
    }
    if (const auto & drops = merger.get_drops();
        !drops.areas.empty() || !drops.components.empty() || !drops.apps.empty() || !drops.functions.empty()) {
      auto & recorded = merged.drops[pfr.peer_name];
      recorded.areas.insert(drops.areas.begin(), drops.areas.end());
      recorded.components.insert(drops.components.begin(), drops.components.end());
      recorded.apps.insert(drops.apps.begin(), drops.apps.end());
      recorded.functions.insert(drops.functions.begin(), drops.functions.end());
    }
    for (const auto & dropped : merger.get_dropped()) {
      collisions.emplace_back(concat({pfr.peer_name, "\n", dropped}),
                              concat({"Entity ID collision: ", dropped, " from peer '", pfr.peer_name,
                                      "' not served, and the peer's references to it are removed"}));
    }
  }

  // Reclassify Component routing entries against the fully-merged Component
  // set. Hierarchical parents (Components referenced as parent_component_id by
  // another Component) are removed from the routing table so they are served
  // locally with the merged view, mirroring Areas and Functions. Leaves keep
  // routing to the owning peer. Multi-peer leaf collisions surface as warnings.
  std::unordered_set<std::string> all_component_ids;
  all_component_ids.reserve(merged.components.size());
  for (const auto & c : merged.components) {
    all_component_ids.insert(c.id);
  }
  for (auto it = merged.routing_table.begin(); it != merged.routing_table.end();) {
    if (all_component_ids.count(it->first) > 0u) {
      it = merged.routing_table.erase(it);
    } else {
      ++it;
    }
  }
  auto classified = classify_component_routing(merged.components, peer_component_claims);
  for (auto & [id, name] : classified.routing_table) {
    merged.routing_table[id] = std::move(name);
  }
  merged.leaf_warnings = std::move(classified.leaf_warnings);

  for (const auto & w : merged.leaf_warnings) {
    std::string peers_str;
    for (size_t i = 0; i < w.peer_names.size(); ++i) {
      if (i > 0u) {
        peers_str += ", ";
      }
      peers_str += w.peer_names[i];
    }
    collisions.emplace_back(concat({"leaf\n", w.entity_id, "\n", peers_str}),
                            concat({"Leaf Component '", w.entity_id, "' announced by multiple peers: ", peers_str,
                                    ". Routing uses last-writer-wins."}));
  }

  // A collision is a standing property of the peers' declarations and is met
  // again on every refresh, so it is logged when it first appears and not
  // again until it has gone away and come back. The current set replaces the
  // remembered one, which is what re-arms a collision that went away.
  std::vector<const std::string *> new_collisions;
  {
    std::lock_guard<std::mutex> lock(logged_collisions_mutex_);
    std::unordered_set<std::string> current;
    for (const auto & [key, message] : collisions) {
      if (current.insert(key).second && logged_collisions_.count(key) == 0u) {
        new_collisions.push_back(&message);
      }
    }
    logged_collisions_ = std::move(current);
  }

  if (logger) {
    for (const auto & msg : classified.malformed_parent_warnings) {
      MEDKIT_LOG_WARN(*logger, "Aggregation: %s", msg.c_str());
    }
    for (const auto * message : new_collisions) {
      MEDKIT_LOG_WARN(*logger, "%s", message->c_str());
    }
  }

  // Each entity carries its own routing decision, so a request reads it off
  // the entity it found, from the same cache generation, and never off a table
  // a later merge has already replaced. An entry is the entity's only when the
  // entity is that peer's: an Area, App or Function is routed when the peer
  // declared it alone (its `source`), a Component also when the peer is merged
  // into it - the classification above leaves Component entries only for
  // Components. Set on every entity, so nothing from a previous merge survives.
  //
  // An entity routed to a peer this refresh found unreachable cannot be served:
  // its requests go to that peer. It is marked so, whatever else contributes it
  // - a Component merged from this gateway and a silent peer is that peer's to
  // serve, and forwarding there would only fail.
  std::unordered_set<std::string> unreachable_peers;
  for (const auto & peer : unread_peers) {
    if (peer.reachability == Reachability::kUnreachable) {
      unreachable_peers.insert(peer.name);
    }
  }
  auto stamp_routes = [&merged, &unreachable_peers](auto & entities, bool merged_contributor_routes) {
    for (auto & entity : entities) {
      entity.routed_to.clear();
      auto it = merged.routing_table.find(entity.id);
      if (it == merged.routing_table.end()) {
        continue;
      }
      const std::string tag = "peer:" + it->second;
      const bool own = entity.source == tag ||
                       (merged_contributor_routes && std::find(entity.contributors.begin(), entity.contributors.end(),
                                                               tag) != entity.contributors.end());
      if (own) {
        entity.routed_to = it->second;
        if (unreachable_peers.count(it->second) > 0u) {
          mark_unreachable(entity);
        }
      }
    }
  };
  // An entity this gateway contributes and serves itself is reachable here,
  // whatever a peer merged into it reported: a Component the classification
  // made a parent is served from the merged view, not by the peer.
  auto serve_here = [](auto & entities) {
    for (auto & entity : entities) {
      if (entity.routed_to.empty() &&
          std::find(entity.contributors.begin(), entity.contributors.end(), "local") != entity.contributors.end()) {
        entity.available = true;
      }
    }
  };
  stamp_routes(merged.areas, false);
  stamp_routes(merged.components, true);
  stamp_routes(merged.apps, false);
  stamp_routes(merged.functions, false);
  serve_here(merged.components);

  return merged;
}

void AggregationManager::set_leaf_warnings(std::vector<LeafCollisionWarning> warnings) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  leaf_warnings_ = std::move(warnings);
}

std::vector<LeafCollisionWarning> AggregationManager::get_leaf_warnings() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return leaf_warnings_;
}

std::string AggregationManager::get_peer_url(const std::string & peer_name) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);

  const auto * peer = find_peer(peer_name);
  if (peer != nullptr) {
    return peer->url();
  }
  return "";
}

void AggregationManager::forward_request(const std::string & peer_name, const httplib::Request & req,
                                         httplib::Response & res) {
  forward_request(peer_name, req, res, req.path);
}

void AggregationManager::forward_request(const std::string & peer_name, const httplib::Request & req,
                                         httplib::Response & res, const std::string & target_path) {
  // Find peer under lock, take shared_ptr copy for lifetime safety, then release
  // before network I/O. The shared_ptr keeps the PeerClient alive even if
  // remove_discovered_peer() erases it from peers_ concurrently.
  std::shared_ptr<PeerClient> peer;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    peer = find_peer_shared(peer_name);
  }

  if (!peer) {
    res.status = 502;
    nlohmann::json error_body;
    error_body["error_code"] = ERR_VENDOR_ERROR;
    error_body["vendor_code"] = "x-medkit-peer-unavailable";
    error_body["message"] = "Peer '" + peer_name + "' is not known to this gateway";
    res.set_content(error_body.dump(), "application/json");
    return;
  }

  // Validate forwarded path - only allow SOVD API paths to prevent SSRF
  // to internal peer endpoints (e.g., /metrics, /debug, /admin). The path is
  // checked whether it came from the client or was built by a caller from
  // client-supplied ids; both are equally untrusted.
  if (target_path.rfind("/api/v1/", 0) != 0) {
    res.status = 400;
    nlohmann::json error_body;
    error_body["error_code"] = ERR_INVALID_REQUEST;
    error_body["message"] = "Forwarded request path must start with /api/v1/";
    res.set_content(error_body.dump(), "application/json");
    return;
  }

  // A forward carries the instance ids of the gateways it passed through. One
  // that reaches this gateway again, or would go to a peer it passed through,
  // went round a cycle of gateways that aggregate each other; sent on, it would
  // bounce until every worker of the gateways on the cycle waits on another. It
  // ends here. The peer is checked before sending: its workers may all wait on
  // this gateway, and a request queued there would wait until the forward timeout.
  auto visited = split_fan_out_visited(req.get_header_value(kFanOutVisitedHeader));
  const auto on_path = [&visited](const std::string & id) {
    return !id.empty() && std::find(visited.begin(), visited.end(), id) != visited.end();
  };
  const bool came_back = on_path(instance_id_);
  const bool peer_on_path = on_path(peer->instance_id());
  const bool too_long =
      visited.size() >= kMaxFanOutVisited || std::any_of(visited.begin(), visited.end(), [](const std::string & id) {
        return id.size() > kMaxFanOutVisitedIdLength;
      });
  if (came_back || peer_on_path || too_long) {
    const std::string why = came_back      ? "came back to this gateway"
                            : peer_on_path ? "already passed through peer '" + peer_name + "'"
                                           : "passed through too many gateways";
    if (!loop_warned_.exchange(true)) {
      MEDKIT_LOG_WARN(logger_,
                      "Aggregation: a request for %s %s and is not forwarded to peer '%s'. Gateways that aggregate "
                      "each other are a configuration error.",
                      target_path.c_str(), why.c_str(), peer_name.c_str());
    } else {
      MEDKIT_LOG_DEBUG(logger_, "Aggregation: a request for %s %s and is not forwarded to peer '%s'",
                       target_path.c_str(), why.c_str(), peer_name.c_str());
    }
    res.status = 508;
    nlohmann::json error_body;
    error_body["error_code"] = ERR_VENDOR_ERROR;
    error_body["vendor_code"] = ERR_X_MEDKIT_PEER_LOOP;
    error_body["message"] = "Request for " + target_path + " " + why + "; the gateways aggregate each other";
    res.set_content(error_body.dump(), "application/json");
    return;
  }
  visited.push_back(instance_id_);
  std::string visited_value;
  for (const auto & id : visited) {
    visited_value += visited_value.empty() ? id : "," + id;
  }

  // The path is sent as given. A caller that forwards a request for an entity
  // this gateway renamed on collision names it by the id the peer knows it by,
  // which only the rename the merge recorded on the entity can say: reading
  // `<peer>__` off the path would also strip it from a peer's own entity whose
  // id merely starts that way.
  httplib::Request modified_req = req;
  modified_req.path = target_path;
  // An older owner accepts only "reset" for "/reset". Adapt at the hop
  // facing that owner, even if a previous gateway already projected the
  // URL onto a member. Never retry a POST or rewrite a topic path.
  if (!peer->supports_root_operation_paths()) {
    if (const auto entity = locate_entity_segment(target_path)) {
      const auto offset = entity->id_pos + entity->id_len;
      constexpr std::string_view root = "/operations//";
      if (target_path.compare(offset, root.size(), root) == 0) {
        const auto end = target_path.find('/', offset + root.size());
        constexpr std::string_view executions = "/executions";
        if (end != std::string::npos && end > offset + root.size() &&
            target_path.compare(end, executions.size(), executions) == 0 &&
            (end + executions.size() == target_path.size() || target_path[end + executions.size()] == '/')) {
          modified_req.path.erase(offset + root.size() - 1, 1);
        }
      }
    }
  }
  modified_req.headers.erase(kFanOutVisitedHeader);
  modified_req.set_header(kFanOutVisitedHeader, visited_value);

  peer->forward_request(modified_req, res);
}

AggregationManager::FanOutResult AggregationManager::fan_out_get(const std::string & path,
                                                                 const std::string & auth_header,
                                                                 const std::vector<std::string> * target_peers,
                                                                 const httplib::Headers & extra_headers) {
  // Per-peer result collected by each async task
  struct PeerResult {
    std::string peer_name;
    bool success{false};
    bool complete_collection{false};
    /// Wire token for why this peer failed, from `peer_failure_reason`. Empty
    /// on success. Built here rather than discarded, which is what left every
    /// fan-out failure indistinguishable on the wire.
    std::string failure_reason;
    nlohmann::json items = nlohmann::json::array();
    /// The `x-medkit` object of the answer, when it has one.
    std::shared_ptr<const nlohmann::json> x_medkit;
    /// What the peer itself could not reach, when it fanned out further.
    std::vector<dto::PeerFailure> nested_failures;
  };

  // A non-null, empty target list means "no peers match" - skip fan-out
  // entirely so callers don't see spurious partial flags. Keep the
  // merged_items invariant (always a JSON array, never null) for downstream
  // .is_array() checks.
  if (target_peers != nullptr && target_peers->empty()) {
    FanOutResult empty_result;
    empty_result.merged_items = nlohmann::json::array();
    return empty_result;
  }

  std::vector<std::string> visited;
  if (auto it = extra_headers.find(kFanOutVisitedHeader); it != extra_headers.end()) {
    visited = split_fan_out_visited(it->second);
  }

  // Snapshot the peers to ask under lock, release before network I/O.
  // When target_peers is non-null, restrict the snapshot to matching peers.
  std::vector<std::shared_ptr<PeerClient>> snapshot;
  // Peers this request should reach that are marked unhealthy. They are not
  // asked, and each is a failed peer: the answer must not look complete.
  std::vector<std::string> unhealthy;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    for (const auto & peer : peers_) {
      if (target_peers != nullptr &&
          std::find(target_peers->begin(), target_peers->end(), peer->name()) == target_peers->end()) {
        continue;
      }
      // Already answered for this request. Asked anyway it would answer empty,
      // but only once one of its workers is free, and every worker it has may
      // be waiting on this gateway.
      if (!visited.empty()) {
        const auto peer_id = peer->instance_id();
        if (!peer_id.empty() && std::find(visited.begin(), visited.end(), peer_id) != visited.end()) {
          continue;
        }
      }
      if (!peer->is_healthy()) {
        unhealthy.push_back(peer->name());
        continue;
      }
      snapshot.push_back(peer);
    }
  }

  // Fan out GET requests in parallel via std::async to reduce worst-case
  // latency from N * timeout_ms (sequential) to just timeout_ms (parallel).
  httplib::Headers headers{{"X-Medkit-No-Fan-Out", "1"}};
  headers.insert(extra_headers.begin(), extra_headers.end());
  std::vector<std::future<PeerResult>> futures;
  futures.reserve(snapshot.size());
  for (auto & peer : snapshot) {
    futures.push_back(std::async(std::launch::async, [peer, path, auth_header, headers]() {
      PeerResult pr;
      pr.peer_name = peer->name();

      auto result = peer->forward_and_get_json("GET", path, auth_header, headers);
      if (!result.has_value() && (result.error().kind == PeerFailureKind::kEntityNotFound ||
                                  result.error().kind == PeerFailureKind::kResourceNotSupported)) {
        // The peer holds nothing by the id in the path, or does not serve the
        // resource at all, so it has nothing to add. That is an answer, not a
        // failed peer: counting it as one marks a complete result partial and
        // names a healthy peer as failed.
        pr.success = true;
        return pr;
      }
      if (!result.has_value()) {
        pr.success = false;
        pr.failure_reason = peer_failure_reason(result.error().kind);
        return pr;
      }

      pr.success = true;
      auto & response_json = result.value();
      if (response_json.contains("items") && response_json["items"].is_array()) {
        pr.items = response_json["items"];
        pr.complete_collection = true;
      }
      // A peer that fanned out further and could not reach everything says so.
      // Dropping that would report this answer complete without those items.
      const auto x_medkit = response_json.find("x-medkit");
      const bool peer_partial = x_medkit != response_json.end() && x_medkit->is_object() &&
                                x_medkit->contains("partial") && (*x_medkit)["partial"].is_boolean() &&
                                (*x_medkit)["partial"].get<bool>();
      if (peer_partial) {
        pr.complete_collection = false;
        // The failed peers the peer names, each once and up to
        // kMaxNestedPeerFailures of them, then the reason it gives for each,
        // read in one pass over peer_failures: matching every name against
        // every entry is quadratic in what the peer chose to send. The first
        // entry naming a peer is its reason. A peer that predates
        // peer_failures names no reason; its partial flag meant a peer call
        // that failed, which is what unreachable says.
        std::vector<std::string> nested_names;
        std::unordered_map<std::string, std::optional<std::string>> reasons;
        if (auto names = x_medkit->find("failed_peers"); names != x_medkit->end() && names->is_array()) {
          for (const auto & name : *names) {
            if (nested_names.size() == kMaxNestedPeerFailures) {
              break;
            }
            if (name.is_string() && name.get_ref<const std::string &>().size() <= kMaxNestedPeerNameLength &&
                reasons.emplace(name.get<std::string>(), std::nullopt).second) {
              nested_names.push_back(name.get<std::string>());
            }
          }
        }
        size_t unsettled = reasons.size();
        if (auto failures = x_medkit->find("peer_failures"); failures != x_medkit->end() && failures->is_array()) {
          for (const auto & failure : *failures) {
            if (unsettled == 0) {
              break;
            }
            if (!failure.is_object()) {
              continue;
            }
            const auto named = failure.find("peer");
            if (named == failure.end() || !named->is_string()) {
              continue;
            }
            auto reason = reasons.find(named->get_ref<const std::string &>());
            if (reason == reasons.end() || reason->second.has_value()) {
              continue;
            }
            const auto why = failure.find("reason");
            const bool readable = why != failure.end() && why->is_string() &&
                                  why->get_ref<const std::string &>().size() <= kMaxNestedPeerReasonLength;
            reason->second = readable ? why->get<std::string>() : "unreachable";
            --unsettled;
          }
        }
        // Listed in the order the peer named them until the next entry would
        // take the answer past kMaxNestedPeerFailureBytes. The names left out
        // keep the answer partial all the same.
        size_t added_bytes = 0;
        for (const auto & name : nested_names) {
          auto failure = dto::PeerFailure{pr.peer_name + "/" + name, reasons[name].value_or("unreachable")};
          added_bytes += failure.peer.size() + failure.reason.size();
          if (added_bytes > kMaxNestedPeerFailureBytes) {
            break;
          }
          pr.nested_failures.push_back(std::move(failure));
        }
        // Partial with nobody named breaks the contract this route promises.
        if (pr.nested_failures.empty()) {
          pr.nested_failures.push_back(dto::PeerFailure{pr.peer_name, "invalid-response"});
        }
      }
      if (x_medkit != response_json.end() && x_medkit->is_object()) {
        pr.x_medkit = std::make_shared<const nlohmann::json>(std::move(*x_medkit));
      }
      return pr;
    }));
  }

  // Merge results from all peers
  FanOutResult fan_out_result;
  fan_out_result.merged_items = nlohmann::json::array();
  for (auto & name : unhealthy) {
    fan_out_result.is_partial = true;
    fan_out_result.peer_failures.push_back(dto::PeerFailure{name, peer_failure_reason(PeerFailureKind::kUnreachable)});
    fan_out_result.failed_peers.push_back(std::move(name));
  }
  for (auto & f : futures) {
    auto pr = f.get();
    if (!pr.success) {
      fan_out_result.is_partial = true;
      fan_out_result.peer_failures.push_back(dto::PeerFailure{pr.peer_name, std::move(pr.failure_reason)});
      fan_out_result.failed_peers.push_back(std::move(pr.peer_name));
      continue;
    }
    if (pr.complete_collection) {
      fan_out_result.complete_collections.insert(pr.peer_name);
    }
    for (auto & item : pr.items) {
      fan_out_result.merged_items.push_back(std::move(item));
      fan_out_result.item_peers.push_back(pr.peer_name);
      fan_out_result.item_x_medkit.push_back(pr.x_medkit);
    }
    for (auto & failure : pr.nested_failures) {
      fan_out_result.is_partial = true;
      fan_out_result.failed_peers.push_back(failure.peer);
      fan_out_result.peer_failures.push_back(std::move(failure));
    }
  }

  return fan_out_result;
}

nlohmann::json AggregationManager::get_peer_status() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);

  nlohmann::json status_array = nlohmann::json::array();
  for (const auto & peer : peers_) {
    nlohmann::json peer_obj;
    peer_obj["name"] = peer->name();
    peer_obj["url"] = peer->url();
    peer_obj["status"] = peer->is_healthy() ? "online" : "offline";
    status_array.push_back(peer_obj);
  }
  return status_array;
}

std::vector<PeerEndpoint> AggregationManager::healthy_peer_endpoints() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<PeerEndpoint> endpoints;
  for (const auto & peer : peers_) {
    if (peer->is_healthy()) {
      endpoints.push_back(PeerEndpoint{peer->name(), peer->url()});
    }
  }
  return endpoints;
}

PeerClient * AggregationManager::find_peer(const std::string & name) const {
  for (const auto & peer : peers_) {
    if (peer->name() == name) {
      return peer.get();
    }
  }
  return nullptr;
}

tl::expected<nlohmann::json, PeerError> AggregationManager::get_json_from_peer(const std::string & peer_name,
                                                                               const std::string & path,
                                                                               const std::string & auth_header) const {
  std::shared_ptr<PeerClient> peer;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    peer = find_peer_shared(peer_name);
  }
  if (!peer) {
    return tl::unexpected(
        PeerError{PeerFailureKind::kUnreachable, "Peer '" + peer_name + "' is not known to this gateway"});
  }
  return peer->forward_and_get_json("GET", path, auth_header, httplib::Headers{{"X-Medkit-No-Fan-Out", "1"}});
}

std::shared_ptr<PeerClient> AggregationManager::find_peer_shared(const std::string & name) const {
  for (const auto & peer : peers_) {
    if (peer->name() == name) {
      return peer;
    }
  }
  return nullptr;
}

}  // namespace ros2_medkit_gateway
