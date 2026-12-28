// Copyright 2026 mfaferek93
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

#include "ros2_medkit_gateway/http/handlers/sse_fault_handler.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstring>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/core/faults/fault_json.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/http_utils.hpp"
#include "ros2_medkit_gateway/core/http/stream_ids.hpp"
#include "ros2_medkit_gateway/core/models/error_info.hpp"
#include "ros2_medkit_gateway/http/detail/primitives.hpp"
#include "ros2_medkit_gateway/http/detail/sse_peer.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

namespace fd = ros2_medkit::fault_detection;

namespace {

std::string sanitize_sse_event_type(std::string event_type) {
  event_type.erase(std::remove(event_type.begin(), event_type.end(), '\r'), event_type.end());
  event_type.erase(std::remove(event_type.begin(), event_type.end(), '\n'), event_type.end());
  return event_type;
}

}  // namespace

SSEFaultHandler::SSEFaultHandler(HandlerContext & ctx, std::shared_ptr<SSEClientTracker> client_tracker)
  : SSEFaultHandler(ctx, std::move(client_tracker), std::chrono::seconds(kKeepaliveIntervalSec)) {
}

SSEFaultHandler::SSEFaultHandler(HandlerContext & ctx, std::shared_ptr<SSEClientTracker> client_tracker,
                                 std::chrono::milliseconds keepalive_interval)
  : SSEFaultHandler(ctx, std::move(client_tracker), keepalive_interval, draw_first_event_id()) {
}

uint64_t SSEFaultHandler::draw_first_event_id() {
  return draw_first_stream_id();
}

SSEFaultHandler::SSEFaultHandler(HandlerContext & ctx, std::shared_ptr<SSEClientTracker> client_tracker,
                                 std::chrono::milliseconds keepalive_interval, uint64_t first_event_id)
  : ctx_(ctx)
  , client_tracker_(std::move(client_tracker))
  , first_event_id_(first_event_id)
  , next_event_id_(first_event_id_)
  , keepalive_interval_(keepalive_interval > std::chrono::milliseconds::zero()
                            ? keepalive_interval
                            : std::chrono::seconds(kKeepaliveIntervalSec)) {
  if (keepalive_interval <= std::chrono::milliseconds::zero()) {
    MEDKIT_LOG_WARN(HandlerContext::logger(),
                    "Non-positive SSE keepalive override %" PRId64 "ms rejected; using default %ds",
                    keepalive_interval.count(), kKeepaliveIntervalSec);
  }

  if (auto * fault_source = ctx_.services().fault_events(); fault_source != nullptr) {
    fault_subscription_ = fault_source->subscribe([this](const fd::FaultEventRecord & event) {
      on_fault_event(event);
    });
  }

  // The aggregation manager is looked up per call rather than captured here:
  // it is wired onto the context during gateway start-up and this handler is
  // built in the same pass, so a pointer taken now can be the null one.
  peer_relay_ = std::make_unique<PeerFaultRelay>(
      [this]() {
        std::vector<RelayTarget> targets;
        auto * agg = ctx_.aggregation_manager();
        if (agg == nullptr) {
          return targets;
        }
        for (const auto & endpoint : agg->healthy_peer_endpoints()) {
          // This gateway's own credential, never a client's. A relay is one
          // connection shared by every local client, so there is no single
          // client whose token it could carry, and sending the one that
          // happened to open it would serve every later client events fetched
          // with somebody else's credentials.
          targets.push_back(RelayTarget{endpoint.name, endpoint.url, agg->peer_auth_header()});
        }
        return targets;
      },
      // The peer's own route, not this gateway's configured prefix: what is
      // being addressed is a ros2_medkit gateway on the other side, which is
      // what PeerClient assumes everywhere else too.
      std::string(API_BASE_PATH) + "/faults/stream",
      [this](const StreamEvent & event) {
        on_peer_event(event);
      });

  MEDKIT_LOG_INFO(HandlerContext::logger(), "SSE fault handler initialized, event source %s, max_clients=%zu",
                  fault_subscription_ ? "attached" : "absent", client_tracker_->max_clients());
}

SSEFaultHandler::~SSEFaultHandler() {
  // Signal shutdown and wake up any waiting clients
  request_shutdown();
  // Before the queue-lock wait below: closing a peer stream joins its reader
  // thread, and that thread may be inside on_peer_event holding nothing but
  // wanting queue_mutex_.
  if (peer_relay_) {
    peer_relay_->shutdown();
  }

  // The per-stream unregister deleter dereferences this handler (it locks
  // queue_mutex_ and erases from clients_) and runs whenever the framework
  // destroys the content provider. Hold destruction until every closure is
  // gone so that deleter can never run on a dead handler.
  std::unique_lock<std::mutex> lock(queue_mutex_);
  queue_cv_.wait(lock, [this] {
    return clients_.empty();
  });
}

void SSEFaultHandler::request_shutdown() {
  fault_subscription_.reset();
  if (peer_relay_) {
    peer_relay_->shutdown();
  }
  if (shutdown_flag_.exchange(true)) {
    return;
  }
  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_cv_.notify_all();
}

std::optional<uint64_t> SSEFaultHandler::delivered_watermark_locked() const {
  std::optional<uint64_t> watermark;
  for (const auto & cursor : clients_) {
    watermark = watermark ? std::min(*watermark, cursor->last_delivered) : cursor->last_delivered;
  }
  return watermark;
}

std::deque<SSEFaultHandler::QueuedEvent>::iterator SSEFaultHandler::find_superseded_locked(bool updates_only) {
  // Keyed on the record, not the code: a record is (fault_code, owner), so two
  // sources reporting one per_source code are two faults, and one owner's newer event says
  // nothing about the other owner's record. Keyed on the peer as well: a fault
  // is unique on the gateway that raised it and nowhere else, so two peers
  // reporting the same record are reporting two faults. Treating either as the
  // newer state of the other would delete a live fault from a client's view.
  // The record's owner names it. An event without one (from a peer whose fault
  // manager predates owners) falls back to its first reporting source.
  auto supersede_key = [](const QueuedEvent & queued) {
    const auto & fault = queued.event.fault;
    std::string owner = fault.owner;
    if (owner.empty() && !fault.reporting_sources.empty()) {
      owner = fault.reporting_sources.front();
    }
    return queued.peer + '\0' + queued.event.fault.fault_code + '\0' + owner;
  };
  std::unordered_map<std::string, std::size_t> newest_index;
  for (std::size_t i = 0; i < event_queue_.size(); ++i) {
    newest_index[supersede_key(event_queue_[i])] = i;
  }
  for (std::size_t i = 0; i < event_queue_.size(); ++i) {
    const auto & entry = event_queue_[i].event;
    const auto key = supersede_key(event_queue_[i]);
    // An auto-clear cascade lists its symptoms only here; those codes get no
    // event of their own, so this entry is never redundant.
    if (!entry.auto_cleared_codes.empty()) {
      continue;
    }
    if (updates_only && entry.event_type != fd::fault_event_type::kUpdated) {
      continue;
    }
    if (newest_index[key] != i) {
      return event_queue_.begin() + static_cast<std::ptrdiff_t>(i);
    }
  }
  return event_queue_.end();
}

bool SSEFaultHandler::has_pending_locked(uint64_t last_event_id, bool relay_peers) const {
  if (relay_peers) {
    return !event_queue_.empty() && event_queue_.back().id > last_event_id;
  }
  // A suppressed client is owed only what this gateway saw itself, so the
  // newest entry is not enough to answer: the tail may be entirely relayed.
  for (auto it = event_queue_.rbegin(); it != event_queue_.rend(); ++it) {
    if (it->id <= last_event_id) {
      break;
    }
    if (it->peer.empty()) {
      return true;
    }
  }
  return false;
}

SSEFaultHandler::EvictionStats SSEFaultHandler::evict_to_capacity_locked() {
  EvictionStats stats;
  if (event_queue_.size() <= kMaxBufferedEvents) {
    return stats;
  }

  const auto watermark = delivered_watermark_locked();
  uint64_t newest_lost = 0;

  while (event_queue_.size() > kMaxBufferedEvents) {
    if (!watermark || event_queue_.front().id <= *watermark) {
      newest_lost_id_ = std::max(newest_lost_id_, event_queue_.front().id);
      event_queue_.pop_front();  // nobody attached, or every live client already has it
      continue;
    }
    auto superseded = find_superseded_locked(/*updates_only=*/true);
    if (superseded != event_queue_.end()) {
      event_queue_.erase(superseded);  // newer state survives, no transition erased
      ++stats.coalesced;
      continue;
    }
    // Something a live client is owed has to go. Prefer an entry a newer event
    // of the same record supersedes: the current state still reaches the client
    // even though the transition history does not. Either way it is a real,
    // counted loss.
    auto victim = find_superseded_locked(/*updates_only=*/false);
    if (victim == event_queue_.end()) {
      victim = event_queue_.begin();
    }
    newest_lost = std::max(newest_lost, victim->id);
    newest_lost_id_ = std::max(newest_lost_id_, victim->id);
    for (const auto & cursor : clients_) {
      if (victim->id > cursor->last_collected && (cursor->relay_peers || victim->peer.empty())) {
        ++cursor->unreported_drops;
      }
    }
    event_queue_.erase(victim);
    ++stats.dropped;
  }

  if (stats.dropped > 0) {
    for (const auto & cursor : clients_) {
      if (cursor->last_delivered < newest_lost) {
        ++stats.slow_clients;  // this client was owed at least one lost event
      }
    }
  }
  return stats;
}

void SSEFaultHandler::on_fault_event(const fd::FaultEventRecord & event) {
  // Snapshot entity context before acquiring the queue lock so cache state
  // is pinned to the fault arrival timestamp and the formatting path stays
  // lock-free with respect to the cache.
  auto entity = resolve_entity_context(event.fault);
  QueuedEvent queued;
  queued.event = event;
  queued.entity = std::move(entity);
  enqueue(std::move(queued));
}

ros2_medkit::fault_detection::FaultEventRecord
SSEFaultHandler::relayed_fault_event(const nlohmann::json & payload, const std::string & sse_event_type) {
  ros2_medkit::fault_detection::FaultEventRecord record;
  const auto & type_field = payload.find("event_type");
  record.event_type =
      (type_field != payload.end() && type_field->is_string()) ? type_field->get<std::string>() : sse_event_type;
  if (payload.contains("fault") && payload["fault"].is_object()) {
    const auto & fault = payload["fault"];
    if (fault.contains("fault_code") && fault["fault_code"].is_string()) {
      record.fault.fault_code = fault["fault_code"].get<std::string>();
    }
    // The supersede key names the record by its owner, or else its first reporting source, so
    // two records of one per_source code on one peer stay two events under backpressure.
    if (fault.contains("owner") && fault["owner"].is_string()) {
      record.fault.owner = fault["owner"].get<std::string>();
    }
    if (fault.contains("reporting_sources") && fault["reporting_sources"].is_array()) {
      for (const auto & source : fault["reporting_sources"]) {
        if (source.is_string()) {
          record.fault.reporting_sources.push_back(source.get<std::string>());
        }
      }
    }
  }
  // The eviction pass never discards an entry that carries a cascade, because
  // those symptom codes get no event of their own and exist nowhere else.
  // Reading them back is what puts a relayed cascade under the same protection
  // as a local one.
  if (payload.contains("auto_cleared_codes") && payload["auto_cleared_codes"].is_array()) {
    for (const auto & code : payload["auto_cleared_codes"]) {
      if (code.is_string()) {
        record.auto_cleared_codes.push_back(code.get<std::string>());
      }
    }
  }

  return record;
}

void SSEFaultHandler::on_peer_event(const StreamEvent & event) {
  // The peer writes the event, and the payload is serialized again below once
  // the attribution is added, which recurses once per level: judged on its
  // text before it is parsed, as every other body a peer sends is.
  if (const auto shape = judge_peer_json(event.data); shape != PeerJsonShape::kAcceptable) {
    MEDKIT_LOG_WARN(HandlerContext::logger(), "Discarding fault event relayed from peer '%s': it %s",
                    event.peer_name.c_str(), describe_peer_json_shape(shape).c_str());
    return;
  }
  auto payload = nlohmann::json::parse(event.data, nullptr, false);
  if (payload.is_discarded() || !payload.is_object()) {
    MEDKIT_LOG_WARN(HandlerContext::logger(), "Discarding unparseable fault event relayed from peer '%s'",
                    event.peer_name.c_str());
    return;
  }

  // The peer names the fault and the transition; both are read back out so the
  // replay buffer's eviction and coalescing work on a relayed event exactly as
  // they do on a local one, without either of them learning about peers.
  // Every read below is type-checked before it is taken. nlohmann's value()
  // throws type_error when the stored value is of another type than the
  // default, and the peer chooses these types: a fault event carrying a
  // numeric event_type would throw out of the relay's reader thread.
  QueuedEvent queued;
  queued.peer = event.peer_name;
  queued.event = relayed_fault_event(payload, event.event_type);

  // Attribution goes next to whatever the peer already put under x-medkit,
  // which for a fault event is the entity it resolved. Overwriting the object
  // would throw that away.
  if (!payload.contains("x-medkit") || !payload["x-medkit"].is_object()) {
    payload["x-medkit"] = nlohmann::json::object();
  }
  auto & attribution = payload["x-medkit"];
  // The peer names that entity by its own ID (`entity_type` is the collection,
  // `apps`), and a stream consumer addresses it here:
  // /{entity_type}/{entity_id}/bulk-data/rosbags/{fault_code}. An App the merge
  // renamed is the local namesake here under the peer's ID, so the ID is named
  // by the one served here, and one the merge dropped, or the peer never
  // declared, is taken out of the attribution: the event still says which peer
  // raised it. Read against the newest index; an event belongs to no request.
  if (attribution.contains("entity_id") && attribution["entity_id"].is_string()) {
    const std::string peer_id = attribution["entity_id"].get<std::string>();
    const std::string collection = attribution.contains("entity_type") && attribution["entity_type"].is_string()
                                       ? attribution["entity_type"].get<std::string>()
                                       : std::string{};
    const auto index = ctx_.services().entity_cache().get_peer_id_index();
    const auto segment = locate_entity_segment("/" + collection + "/" + peer_id);
    const auto served = segment && segment->collection_pos == 0
                            ? served_entity_id(index, segment->type, event.peer_name, peer_id)
                            : served_member_id(index, event.peer_name, peer_id);
    if (served) {
      attribution["entity_id"] = *served;
    } else {
      attribution.erase("entity_id");
      attribution.erase("entity_type");
    }
  }
  attribution["peer"] = event.peer_name;
  queued.relayed_payload = payload.dump();

  enqueue(std::move(queued));
}

void SSEFaultHandler::enqueue(QueuedEvent queued) {
  const std::string event_type = queued.event.event_type;
  const std::string fault_code = queued.event.fault.fault_code;

  uint64_t event_id = 0;
  EvictionStats stats;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);

    // The id is claimed under the same lock that appends, so the buffer stays
    // ordered by id. Claiming it outside was safe while the ROS subscription
    // was the only producer; a relay adds one producer thread per peer, and two
    // of them interleaving between the claim and the append would leave a
    // lower id behind a higher one. Every consumer reads the deque in order and
    // compares against a single `last_event_id`, so out-of-order entries are
    // delivered twice to one client and never to another.
    event_id = next_event_id_.fetch_add(1);
    queued.id = event_id;

    event_queue_.push_back(std::move(queued));
    stats = evict_to_capacity_locked();
  }

  if (stats.coalesced > 0) {
    coalesced_events_.fetch_add(stats.coalesced);
  }

  // Surface real SSE backpressure without spamming the log: the first loss, then
  // one WARN per kDropLogEveryN. Buffer rotation with no client waiting on the
  // evicted event is not counted at all.
  if (stats.dropped > 0) {
    const auto previous = dropped_events_.fetch_add(stats.dropped);
    const auto total = previous + stats.dropped;
    if (previous == 0 || (total / kDropLogEveryN) > (previous / kDropLogEveryN)) {
      MEDKIT_LOG_WARN(HandlerContext::logger(),
                      "SSE fault event lost: %zu event(s) dropped total for %zu slow client(s) "
                      "(buffer cap=%zu, %zu coalesced so far)",
                      total, stats.slow_clients, kMaxBufferedEvents, coalesced_events_.load());
    }
  }

  // Notify all waiting clients
  queue_cv_.notify_all();

  MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Received fault event: %s for %s (id=%" PRIu64 ")", event_type.c_str(),
                   fault_code.c_str(), event_id);
}

void SSEFaultHandler::note_progress_locked(const std::shared_ptr<ClientCursor> & cursor, uint64_t delivered_id) {
  cursor->last_delivered = std::max(cursor->last_delivered, delivered_id);
}

std::function<bool(httplib::DataSink &)> SSEFaultHandler::make_stream_loop(uint64_t initial_last_event_id,
                                                                           bool relay_peers, int tls_fd) {
  // A Last-Event-ID this run can resume from is 0 (no header: replay the
  // buffer) or lies between the event just before the oldest one buffered and
  // the newest issued. Any other id leaves the client with a view of the
  // faults that the buffer cannot bring up to date:
  // - above the newest id: not issued by this run. Kept as the cursor, it
  //   would leave collect_pending permanently empty (a blind stream) and seed
  //   the delivery watermark with an id nobody was ever sent.
  // - below first_event_id_ - 1: not issued by this run either, so an earlier
  //   run's (whose ids start at an unrelated random point). Everything since,
  //   the downtime included, is gone.
  // - below an event the buffer has removed for good (newest_lost_id_): the
  //   client never got it. Not "below the oldest buffered event - 1": the
  //   front may be gone only to coalescing (nothing lost), and a victim can be
  //   dropped from the middle above an id that is still at the front.
  // The client gets a stream_reset frame, then everything still buffered
  // after the newest lost event. The reset tells it the events between
  // its id and the first replayed one are gone, so it re-reads GET /faults;
  // the replay still delivers every transition that is left, e.g. the faults
  // that confirmed after a restart.
  auto cursor = std::make_shared<ClientCursor>();
  std::string opening_frame;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    // Read under the lock that claims ids and appends, so newest and oldest
    // belong to the same state of the buffer.
    const uint64_t next_id = next_event_id_.load();
    const uint64_t newest_id = next_id - 1;
    const uint64_t oldest_id = event_queue_.empty() ? next_id : event_queue_.front().id;
    const bool unresumable = initial_last_event_id > newest_id || initial_last_event_id + 1 < first_event_id_ ||
                             initial_last_event_id < newest_lost_id_;
    if (initial_last_event_id != 0 && unresumable) {
      const bool from_this_run = initial_last_event_id + 1 >= first_event_id_ && initial_last_event_id <= newest_id;
      // The frame's id is the cursor the client resumes from if it drops
      // straight after the reset, so it must itself be resumable: just before
      // the oldest buffered event, or at the newest lost one when a victim
      // was dropped from the middle. Buffered events below a lost one are not
      // replayed: the client re-reads GET /faults, which covers them, and a
      // cursor below the loss would get this reset again on every reconnect.
      const uint64_t resume_id = std::max(oldest_id - 1, newest_lost_id_);
      opening_frame = format_reset_frame(resume_id, from_this_run ? "events_evicted" : "id_unknown");
      MEDKIT_LOG_INFO(HandlerContext::logger(),
                      "SSE fault client cannot resume from Last-Event-ID %" PRIu64 " (buffered %" PRIu64 "..%" PRIu64
                      "); sending stream_reset",
                      initial_last_event_id, oldest_id, newest_id);
      initial_last_event_id = resume_id;
    } else if (initial_last_event_id == 0 && oldest_id > 1) {
      // No cursor yet. A client on a quiet robot may get only keepalives from
      // here on; without an id it would reconnect after a restart with no
      // Last-Event-ID and get a silent empty replay instead of the reset.
      // An id-only block gives it one and fires no event in an EventSource:
      // the id just before the first frame replayed (the newest id when the
      // buffer is empty). Not raised to newest_lost_id_: a client that drops
      // before the first frame then gets a reset it did not strictly need,
      // where a higher id would skip buffered events below the loss unseen.
      initial_last_event_id = oldest_id - 1;
      opening_frame = "id: " + std::to_string(initial_last_event_id) + "\n\n";
    }
    cursor->last_delivered = initial_last_event_id;
    cursor->last_collected = initial_last_event_id;
    cursor->relay_peers = relay_peers;
    clients_.push_back(cursor);
  }

  // Deregisters when the content provider (and with it this closure) is
  // destroyed, which is the only point at which the connection is certainly
  // gone for both the typed and the legacy entry.
  // The guard is built BEFORE acquire(), which opens threads and can throw:
  // a throw after the cursor is registered but before the guard exists would
  // leave that cursor in clients_ for ever, and ~SSEFaultHandler waits for
  // clients_ to empty.
  auto unregister = std::shared_ptr<void>(nullptr, [this, cursor, relay_peers](void *) {
    // The relay goes first, and outside the queue lock. Outside, because
    // closing a peer stream joins a reader thread that may be waiting for
    // exactly that lock inside on_peer_event. First, because the erase below
    // is what releases ~SSEFaultHandler from its wait, and the destructor is
    // free to destroy peer_relay_ the moment it returns - a release() running
    // after that erase would be reaching into a destroyed member.
    if (relay_peers && peer_relay_) {
      peer_relay_->release();
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    clients_.erase(std::remove(clients_.begin(), clients_.end(), cursor), clients_.end());
    queue_cv_.notify_all();  // ~SSEFaultHandler may be waiting for the last closure
  });

  if (relay_peers && peer_relay_) {
    peer_relay_->acquire();
  }

  return [this, cursor, unregister, relay_peers, tls_fd, opening_frame = std::move(opening_frame),
          last_event_id = initial_last_event_id](httplib::DataSink & sink) mutable -> bool {
    // Formatting happens under the lock, writing does not: the buffer now
    // erases from the middle to coalesce, so holding an iterator across a
    // write would be a use-after-free.
    auto collect_pending = [this, cursor, &last_event_id, relay_peers]() {
      std::vector<std::pair<uint64_t, std::string>> pending;
      // Events this client was owed are gone. It is told the way a client that
      // reconnects past a loss is, before it gets what is left. The id is the
      // client's own cursor, not the newest lost one: what is left can lie
      // below a victim dropped from the middle, and ids must not go backwards.
      if (cursor->unreported_drops > 0) {
        pending.emplace_back(last_event_id,
                             format_reset_frame(last_event_id, "events_evicted", cursor->unreported_drops));
        cursor->unreported_drops = 0;
      }
      if (!event_queue_.empty()) {
        cursor->last_collected = std::max(cursor->last_collected, event_queue_.back().id);
      }
      for (const auto & queued : event_queue_) {
        if (queued.id <= last_event_id) {
          continue;
        }
        // Suppression has to bite HERE, not only where the relay is opened.
        // The buffer is shared by every client, so a relayed event put there
        // for one client would otherwise be delivered to a client that asked
        // for the local graph only - which is what an aggregating peer asks
        // for, and is what would carry an event round a chain of them.
        if (!relay_peers && !queued.peer.empty()) {
          // Still counts as delivered: the id is not owed to this client, and
          // leaving it behind would hold the watermark down for everyone.
          //
          // The cursor is moved with it, not only this loop's own copy. The
          // shared one is what eviction reads to decide whose unread events it
          // is discarding, and has_pending_locked applies the same suppression,
          // so a tail of relayed-only events never wakes this client to correct
          // it. Left behind, a relayed-fault burst that overflows the buffer
          // between two keepalives is booked as drops owed to a client that
          // never asked for those events.
          last_event_id = queued.id;
          note_progress_locked(cursor, queued.id);
          continue;
        }
        pending.emplace_back(queued.id, format_sse_event(queued));
      }
      return pending;
    };

    auto flush = [this, &sink, &cursor, &last_event_id](const std::vector<std::pair<uint64_t, std::string>> & pending) {
      for (const auto & [id, sse_msg] : pending) {
        if (!sink.write(sse_msg.data(), sse_msg.size())) {
          return false;  // Client disconnected
        }
        last_event_id = id;
      }
      std::lock_guard<std::mutex> lock(queue_mutex_);
      note_progress_locked(cursor, last_event_id);
      return true;
    };

    // Before anything else: the reset for a client that cannot resume, or the
    // id-only block for a client that has no cursor yet.
    if (!opening_frame.empty()) {
      if (!sink.write(opening_frame.data(), opening_frame.size())) {
        return false;
      }
      opening_frame.clear();
    }

    // First, send any buffered events the client missed (for reconnection)
    {
      std::vector<std::pair<uint64_t, std::string>> pending;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        pending = collect_pending();
      }
      if (!pending.empty() && !flush(pending)) {
        return false;
      }
    }

    // Check idle sockets independently of the wire keepalive cadence. The
    // probe uses httplib's socket liveness check, not another SSE write.
    constexpr auto disconnect_check_interval = std::chrono::milliseconds(250);

    while (true) {
      // A peer that appeared or went away since the last wakeup. Cheap - a
      // comparison of two small name sets - and it removes the need for a
      // timer of its own, because the loop already wakes on every event and at
      // least once per keepalive interval.
      if (relay_peers && peer_relay_) {
        peer_relay_->reconcile();
      }

      std::vector<std::pair<uint64_t, std::string>> pending;
      bool keepalive_due = false;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);

        // Predicate form: an event enqueued between the last flush and this
        // wait already spent its notify_all while nobody was waiting; a plain
        // wait_for would sleep the full keepalive interval on top of it.
        const auto keepalive_deadline = std::chrono::steady_clock::now() + keepalive_interval_;
        bool woke = false;
        while (true) {
          const auto deadline =
              std::min(keepalive_deadline, std::chrono::steady_clock::now() + disconnect_check_interval);
          woke = queue_cv_.wait_until(lock, deadline, [this, &cursor, &last_event_id, relay_peers] {
            return shutdown_flag_.load() || cursor->unreported_drops > 0 ||
                   has_pending_locked(last_event_id, relay_peers);
          });

          if (shutdown_flag_.load()) {
            return false;  // Handler is shutting down
          }
          if (woke || std::chrono::steady_clock::now() >= keepalive_deadline) {
            break;
          }

          // A socket check can block on the transport's write timeout, so
          // never hold the queue lock across it. Keep the original deadline
          // so these checks neither reset the keepalive nor send extra frames.
          lock.unlock();
          if (http::detail::tls_peer_closed(tls_fd) || !sink.is_writable()) {
            return false;  // Client disconnected / socket no longer writable
          }
          lock.lock();
        }

        pending = collect_pending();
        keepalive_due = !woke && pending.empty();
      }

      if (keepalive_due) {
        const char * keepalive = ":keepalive\n\n";
        if (!sink.write(keepalive, strlen(keepalive))) {
          return false;  // Client disconnected
        }
        // A completed keepalive write is proof the connection is alive even
        // when there is nothing to deliver.
        std::lock_guard<std::mutex> lock(queue_mutex_);
        note_progress_locked(cursor, last_event_id);
        continue;
      }

      if (pending.empty()) {
        continue;  // Spurious wakeup
      }
      if (!flush(pending)) {
        return false;
      }
    }

    return true;
  };
}

http::Result<http::SseStream> SSEFaultHandler::sse_stream(const http::TypedRequest & req) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  if (!client_tracker_->try_connect()) {
    MEDKIT_LOG_WARN(HandlerContext::logger(), "SSE client limit reached (%zu), rejecting connection from %s",
                    client_tracker_->max_clients(), raw_req.remote_addr.c_str());
    ErrorInfo err;
    err.code = ERR_SERVICE_UNAVAILABLE;
    err.message = "Maximum number of SSE clients reached. Please try again later.";
    err.http_status = 503;
    return tl::make_unexpected(std::move(err));
  }

  MEDKIT_LOG_INFO(HandlerContext::logger(), "SSE fault client connected from %s (%zu/%zu)", raw_req.remote_addr.c_str(),
                  client_tracker_->connected_clients(), client_tracker_->max_clients());

  const uint64_t last_event_id = parse_last_event_id(req.header("Last-Event-ID").value_or(std::string{}));

  // The framework's `reg.sse` wrapper drives the chunked content provider and
  // calls `next_event` until it returns false. We pair the loop with a
  // tracker-release shared_ptr so the per-client counter decrements when the
  // stream terminates - the framework does not expose a disconnect callback
  // analogous to the legacy `handle_stream`'s 3-arg overload.
  auto release_guard = std::shared_ptr<void>(nullptr, [this, addr = raw_req.remote_addr](void *) {
    client_tracker_->disconnect();
    MEDKIT_LOG_INFO(HandlerContext::logger(), "SSE fault client disconnected from %s", addr.c_str());
  });

  // An aggregating gateway relaying from another sends X-Medkit-No-Fan-Out,
  // the same header the collection routes use to stop a request going round a
  // chained or bidirectional peering. Serve that request from the local graph
  // only.
  const bool relay_peers = !req.header("X-Medkit-No-Fan-Out").has_value();
  const int tls_fd = http::detail::tls_socket_fd(raw_req);
  auto loop = make_stream_loop(last_event_id, relay_peers, tls_fd);
  http::SseStream stream;
  stream.next_event = [loop = std::move(loop), release_guard](httplib::DataSink & sink) mutable {
    return loop(sink);
  };
  return stream;
}

void SSEFaultHandler::handle_stream(const httplib::Request & req, httplib::Response & res) {
  // Check if we're at the combined SSE client limit before accepting connection
  if (!client_tracker_->try_connect()) {
    MEDKIT_LOG_WARN(HandlerContext::logger(), "SSE client limit reached (%zu), rejecting connection from %s",
                    client_tracker_->max_clients(), req.remote_addr.c_str());
    // The legacy raw-route entry calls the framework primitive directly via
    // the friend gate; the HandlerContext public send_* surface has been
    // pruned and the typed `sse_stream` path is the production route.
    ErrorInfo err;
    err.code = ERR_SERVICE_UNAVAILABLE;
    err.message = "Maximum number of SSE clients reached. Please try again later.";
    err.http_status = 503;
    http::detail::write_generic_error(http::detail::FrameworkOrPluginAccess{}, res, err);
    return;
  }

  MEDKIT_LOG_INFO(HandlerContext::logger(), "SSE fault client connected from %s (%zu/%zu)", req.remote_addr.c_str(),
                  client_tracker_->connected_clients(), client_tracker_->max_clients());

  const uint64_t last_event_id =
      req.has_header("Last-Event-ID") ? parse_last_event_id(req.get_header_value("Last-Event-ID")) : 0;

  // Set SSE headers (the typed `reg.sse` path wires Cache-Control and
  // X-Accel-Buffering automatically; this legacy entry preserves the historic
  // header set including Content-Type and Connection: keep-alive that the
  // in-process test fixture asserts on).
  res.set_header("Content-Type", "text/event-stream");
  res.set_header("Cache-Control", "no-cache");
  res.set_header("Connection", "keep-alive");
  res.set_header("X-Accel-Buffering", "no");  // Disable nginx buffering

  const int tls_fd = http::detail::tls_socket_fd(req);
  auto loop = make_stream_loop(last_event_id, !req.has_header("X-Medkit-No-Fan-Out"), tls_fd);

  // Use chunked content provider for streaming
  res.set_chunked_content_provider(
      "text/event-stream",
      [loop = std::move(loop)](size_t /*offset*/, httplib::DataSink & sink) mutable {
        return loop(sink);
      },
      [this, addr = req.remote_addr](bool success) {
        client_tracker_->disconnect();
        MEDKIT_LOG_INFO(HandlerContext::logger(), "SSE fault client disconnected from %s (success=%d)", addr.c_str(),
                        success);
      });
}

std::size_t SSEFaultHandler::relayed_peer_streams() const {
  return peer_relay_ ? peer_relay_->open_streams() : 0;
}

size_t SSEFaultHandler::connected_clients() const {
  return client_tracker_->connected_clients();
}

std::size_t SSEFaultHandler::dropped_events() const {
  return dropped_events_.load();
}

std::size_t SSEFaultHandler::coalesced_events() const {
  return coalesced_events_.load();
}

uint64_t SSEFaultHandler::events_received() const {
  // next_event_id_ starts at first_event_id_ and is incremented once per
  // received event in enqueue, so the difference is the count consumed so far.
  return next_event_id_.load(std::memory_order_relaxed) - first_event_id_;
}

std::string SSEFaultHandler::format_reset_frame(uint64_t resume_id, const std::string & reason, std::size_t dropped) {
  // The FaultStreamEvent shape, so a client parses it like any other frame:
  // there is no fault, so `fault` is empty, and `reason` says why.
  nlohmann::json json_event;
  json_event["event_type"] = kStreamResetEvent;
  json_event["fault"] = nlohmann::json::object();
  const auto now =
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch());
  json_event["timestamp"] = static_cast<double>(now.count()) * 1e-9;
  json_event["reason"] = reason;
  if (dropped > 0) {
    json_event["dropped"] = dropped;
  }

  std::ostringstream sse;
  sse << "id: " << resume_id << "\n";
  sse << "event: " << kStreamResetEvent << "\n";
  sse << "data: " << json_event.dump() << "\n\n";
  return sse.str();
}

std::string SSEFaultHandler::format_sse_event(const QueuedEvent & queued) {
  const auto sanitized_event_type = sanitize_sse_event_type(queued.event.event_type);

  // A relayed event is the peer's own payload. It is emitted under THIS
  // gateway's id, because the id is what Last-Event-ID resumes from and two
  // peers number their events independently - a peer's id would address a
  // position in a stream this gateway does not keep.
  if (!queued.relayed_payload.empty()) {
    std::ostringstream relayed;
    relayed << "id: " << queued.id << "\n";
    relayed << "event: " << sanitized_event_type << "\n";
    relayed << "data: " << queued.relayed_payload << "\n\n";
    return relayed.str();
  }

  nlohmann::json json_event;
  json_event["event_type"] = sanitized_event_type;
  json_event["fault"] = fault_record_to_json(queued.event.fault);

  // Convert timestamp to seconds with nanosecond precision
  constexpr int64_t kNsPerSec = 1000000000LL;
  int64_t timestamp_s = queued.event.timestamp_ns / kNsPerSec;
  int64_t timestamp_rem = queued.event.timestamp_ns % kNsPerSec;
  if (timestamp_rem < 0) {
    --timestamp_s;
    timestamp_rem += kNsPerSec;
  }
  double timestamp_sec = static_cast<double>(timestamp_s) + static_cast<double>(timestamp_rem) * 1e-9;
  json_event["timestamp"] = timestamp_sec;

  // Correlation payload: symptom codes auto-cleared with this event's root
  // cause. These codes get no event of their own, so this is the only place
  // a stream consumer learns about the cascade. Omitted when empty.
  if (!queued.event.auto_cleared_codes.empty()) {
    json_event["auto_cleared_codes"] = queued.event.auto_cleared_codes;
  }

  // SOVD payload extension: nest ``entity_type`` / ``entity_id`` under the
  // ``x-medkit`` response-extension object so global-stream consumers can
  // hit ``/{entity_type}/{entity_id}/bulk-data/rosbags/{fault_code}``
  // directly instead of HEAD-probing every entity. That address is a
  // compatibility one since #620 - bags are keyed by recording id now - and
  // serves the fault's newest recording, which is what a stream consumer
  // reacting to the event it just received wants. Flat ``x-medkit-*``
  // names are reserved for endpoint paths (``/x-medkit-graph``) and error
  // codes, not payload fields.
  if (queued.entity) {
    json_event["x-medkit"] = {{"entity_type", queued.entity->type}, {"entity_id", queued.entity->id}};
  }

  std::ostringstream sse;
  sse << "id: " << queued.id << "\n";
  sse << "event: " << sanitized_event_type << "\n";
  sse << "data: " << json_event.dump() << "\n\n";

  return sse.str();
}

std::optional<SSEFaultHandler::EntityContext>
SSEFaultHandler::resolve_entity_context(const fd::FaultRecord & fault) const {
  // The first reporting source stands for the record: its owner, or for a
  // record that several sources share, one of them.
  if (fault.reporting_sources.empty() || fault.reporting_sources.front().empty()) {
    return std::nullopt;
  }
  const auto & owner = fault.reporting_sources.front();
  const auto & cache = ctx_.services().entity_cache();

  // The documented use of x-medkit is the rosbag address under the named
  // entity, whose download is authorized by the fault scope rule. So the named
  // app is the one whose scope holds the owner, never a namesake of a segment.
  auto entity_id = app_sources_.find_owner(cache, owner);
  if (!entity_id.empty()) {
    return EntityContext{"apps", std::move(entity_id)};
  }

  // A protocol bridge raises its faults under an external component's bare id
  // or a path below it. Entity ids hold no '/', so the first segment is the
  // only candidate. A runtime host component claims no bare id.
  const auto head = owner.substr(0, owner.find('/'));
  if (auto component = cache.get_component(head); component && component->external.value_or(false)) {
    return EntityContext{"components", head};
  }

  MEDKIT_LOG_DEBUG(HandlerContext::logger(),
                   "SSE fault event: no entity owns '%s' (fault_code='%s'); omitting x-medkit extension", owner.c_str(),
                   fault.fault_code.c_str());
  return std::nullopt;
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
