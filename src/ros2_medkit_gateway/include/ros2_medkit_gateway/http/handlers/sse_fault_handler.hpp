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

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_fault_relay.hpp"
#include "ros2_medkit_gateway/core/faults/fault_event_source.hpp"
#include "ros2_medkit_gateway/core/faults/fault_scope.hpp"
#include "ros2_medkit_gateway/core/http/sse_client_tracker.hpp"
#include "ros2_medkit_gateway/core/http/stream_ids.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/http/response_types.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

/**
 * @brief Handler for Server-Sent Events (SSE) fault streaming.
 *
 * Provides real-time fault event notifications via SSE at:
 * - GET /faults/stream
 *
 * Events streamed:
 * - fault_confirmed: When a fault transitions to CONFIRMED status
 * - fault_cleared: When a fault ends (acknowledged clear, or auto-heal)
 * - fault_updated: When fault data changes (last_occurred, severity, reporting sources)
 *
 * Features:
 * - Multi-client support (multiple browsers can connect simultaneously)
 * - Keepalive every 30 seconds to prevent connection timeout
 * - Automatic reconnection support via Last-Event-ID header. Each run starts
 *   numbering at a random id in [1, 2^52], so a run does not know an id from
 *   an earlier one (it is no larger or smaller, only unknown). A
 *   Last-Event-ID the stream cannot resume from - not issued by this run, or
 *   below the newest event the buffer removed for good (rotated out, or
 *   dropped from the middle under its byte cap; a front removed only by
 *   coalescing loses nothing) - gets a `stream_reset` frame first: events it
 *   never received are gone, so it re-reads GET /faults. The frames that
 *   follow replay what is still buffered after the newest lost event, and the
 *   reset's own id is a cursor that resumes.
 * - A stream opened without Last-Event-ID starts with an id-only block
 *   (`id: <n>` and a blank line; no event fires), n being the id just before
 *   the first replayed frame, or the newest id when the buffer is empty. A
 *   client that then sees only keepalives still has a cursor, so after a
 *   restart its reconnect gets the reset instead of a silent empty replay.
 * - A connected client that falls behind the replay buffer gets a
 *   `stream_reset` too, before the next frame it is sent, with the number of
 *   events it lost in `dropped`. Its id is the client's own cursor, so what is
 *   still buffered for the client follows it. A coalesced update is no loss and
 *   sends none.
 * - A `stream_reset` a peer sends is relayed like its fault events, so it is
 *   buffered and can reach a client mid-stream or in a later replay. A client
 *   that reconnects after it still learns that peer lost events; a stale one
 *   costs one extra GET /faults.
 * - On an aggregating gateway, the peers' streams are relayed into this one.
 *   An aggregator runs on its own ROS domain with its own fault_manager that
 *   no producer reports to, so a stream fed from the local graph alone is open,
 *   valid and silent - which reads to a client exactly like a healthy system.
 *   Each relayed event carries the peer it came from in ``x-medkit.peer``.
 *   Replay is over this gateway's OWN ids: two peers number their events
 *   independently, so a `Last-Event-ID` cannot address a position in a merged
 *   stream, and a reconnecting client resumes from what this gateway has
 *   buffered rather than from each peer's own history.
 * - Replay buffer of up to 100 events. Eviction order under overflow:
 *   1. entries every live client has already been sent (free),
 *   2. fault_updated entries superseded by a newer event for the same fault
 *      record, the same code and owner (coalesced - a lagging client still
 *      converges on the correct current state, and no status transition is
 *      erased),
 *   3. transition entries (confirmed / cleared) superseded by a newer event
 *      for the same record - the current state survives but the transition
 *      history is lost, so this IS counted and logged as a drop,
 *   4. the oldest entry, owed and not superseded - counted and logged too.
 */
class SSEFaultHandler {
 public:
  /**
   * @brief Construct SSE fault handler with shared context.
   * @param ctx The shared handler context
   * @param client_tracker Shared SSE client counter (across all SSE handlers)
   *
   * Fault events come from ``ctx.services().fault_events()``; with no source
   * the stream stays open and silent.
   */
  SSEFaultHandler(HandlerContext & ctx, std::shared_ptr<SSEClientTracker> client_tracker);

  /// SSE `event:` of the frame sent to a client that lost events: its
  /// Last-Event-ID cannot be resumed from, or it fell behind the buffer while
  /// connected. It carries no fault; the client re-reads GET /faults.
  static constexpr const char * kStreamResetEvent = "stream_reset";
  /**
   * @brief Test-only constructor that overrides the keepalive interval.
   * @param ctx The shared handler context
   * @param client_tracker Shared SSE client counter (across all SSE handlers)
   * @param keepalive_interval Must be positive; non-positive values fall back to the 30s default.
   */
  SSEFaultHandler(HandlerContext & ctx, std::shared_ptr<SSEClientTracker> client_tracker,
                  std::chrono::milliseconds keepalive_interval);

  /**
   * @brief Test-only constructor that sets the run's first event id instead
   * of drawing it. Lets a test place the new run's ids anywhere relative to a
   * cursor from an earlier run. Must be in [1, kMaxFirstEventId].
   */
  SSEFaultHandler(HandlerContext & ctx, std::shared_ptr<SSEClientTracker> client_tracker,
                  std::chrono::milliseconds keepalive_interval, uint64_t first_event_id);

  /// Upper bound of the random first id (see draw_first_stream_id).
  static constexpr uint64_t kMaxFirstEventId = kMaxFirstStreamId;

  /// A first event id drawn uniformly in [1, kMaxFirstEventId] (see
  /// draw_first_stream_id).
  static uint64_t draw_first_event_id();

  /// Destructor. Signals shutdown, then blocks until every stream closure has
  /// been destroyed: the per-stream unregister deleter locks queue_mutex_ and
  /// touches clients_, so no closure may outlive the handler. The HTTP server
  /// must already be stopping (request_shutdown() makes every loop return
  /// false on its next wakeup) or destruction will wait for it.
  ~SSEFaultHandler();

  // Disable copy/move
  SSEFaultHandler(const SSEFaultHandler &) = delete;
  SSEFaultHandler & operator=(const SSEFaultHandler &) = delete;
  SSEFaultHandler(SSEFaultHandler &&) = delete;
  SSEFaultHandler & operator=(SSEFaultHandler &&) = delete;

  /**
   * @brief Handle GET /faults/stream - SSE stream endpoint (typed RouteRegistry).
   *
   * Returns a `SseStream` whose `next_event` callback the framework drives via
   * cpp-httplib's chunked content provider. On limit-exceeded the factory
   * returns `tl::unexpected(ErrorInfo)` with HTTP 503; the framework renders
   * a SOVD GenericError.
   *
   * Events streamed:
   * @code
   * event: fault_confirmed
   * data: {"event_type":"fault_confirmed","fault":{...},"timestamp":1234567890.123}
   *
   * event: fault_cleared
   * data: {"event_type":"fault_cleared","fault":{...},"timestamp":1234567890.456}
   * @endcode
   */
  http::Result<http::SseStream> sse_stream(const http::TypedRequest & req);

  /**
   * @brief Legacy SSE entry point - drives the chunked content provider on
   * `res` directly.
   *
   * Retained for the in-process unit test fixture (`test_sse_fault_handler`),
   * which exercises the streaming loop without spinning up the typed router.
   * The framework-registered route uses `sse_stream` via `reg.sse`; this
   * overload wraps the same logic and additionally sets the legacy headers
   * (Cache-Control / Connection / X-Accel-Buffering) that the framework wires
   * automatically for the typed path.
   */
  void handle_stream(const httplib::Request & req, httplib::Response & res);

  /**
   * @brief Get the number of currently connected SSE clients.
   */
  size_t connected_clients() const;

  /**
   * @brief Peer streams this gateway currently has open.
   *
   * Zero on a gateway that does not aggregate, and zero on an aggregating one
   * with no client attached - the relay costs an SSE client slot on every peer
   * for as long as it is open, and `sse.max_clients` defaults to 2.
   */
  std::size_t relayed_peer_streams() const;

  /**
   * @brief Events genuinely lost: evicted while still owed to a live client,
   * except fault_updated entries a newer event of the same record supersedes.
   * Includes superseded transitions - their history is gone even though the
   * current state survives.
   *
   * Rotation of the replay buffer with no client attached is NOT a drop.
   */
  std::size_t dropped_events() const;

  /**
   * @brief fault_updated events evicted because a newer event for the same
   * fault code was already buffered. Lagging clients still converge on the
   * correct state and lose no transition, so this is not a loss.
   */
  std::size_t coalesced_events() const;

  /**
   * @brief Total number of fault events received and processed so far.
   *
   * Monotonically increasing (it never resets, even when the replay buffer
   * evicts old events). Lets tests wait deterministically until a published
   * event has actually been consumed by `on_fault_event` - which is where the
   * owning entity is snapshotted - instead of spinning for a fixed time.
   */
  uint64_t events_received() const;

  /// Id of the first event this gateway run issues (see first_event_id_).
  uint64_t first_event_id() const {
    return first_event_id_;
  }

  /**
   * @brief Signal shutdown so in-flight chunked-content-provider loops exit.
   *
   * Call this BEFORE stopping the HTTP server. The server thread's join
   * waits for active request lambdas to return; the SSE lambda sleeps on
   * queue_cv_ until keepalive (30s) so without an early signal the join
   * can exceed the launch_testing shutdown budget (5s SIGINT + 10s SIGTERM)
   * and the process ends up SIGKILLed (exit -9). Setting the flag and
   * notifying wakes the lambda, it returns false, and the http thread exits
   * promptly. Safe to call more than once.
   */
  void request_shutdown();

  /// The fault event of a peer's stream payload, as the relay queues it: the event type, and the
  /// fault code, owner and reporting sources that name the record (the supersede key reads them),
  /// and the cascade's codes. Every field is type-checked; the peer chooses the types.
  /// @param sse_event_type The SSE event name, used when the payload has no string event_type.
  /// Public static for direct unit testing.
  static ros2_medkit::fault_detection::FaultEventRecord relayed_fault_event(const nlohmann::json & payload,
                                                                            const std::string & sse_event_type);

 private:
  /// Build the per-client streaming loop closure used by both `sse_stream`
  /// (typed RouteRegistry path) and `handle_stream` (legacy in-process test
  /// entry). The returned callable is invoked with a `DataSink` and returns
  /// `false` when the client disconnects or `shutdown_flag_` is set.
  /// @param relay_peers Open the peers' streams for the lifetime of this
  /// connection. False when the request carries `X-Medkit-No-Fan-Out`, which
  /// is what an aggregating gateway sends when relaying from another one -
  /// without it a chain would relay the same event back round the loop.
  /// @param tls_fd Non-owning descriptor for the TLS connection, valid only
  /// while the provider runs; -1 for plain HTTP.
  std::function<bool(httplib::DataSink &)> make_stream_loop(uint64_t initial_last_event_id, bool relay_peers,
                                                            int tls_fd);

  /// Callback for events from the fault event source
  void on_fault_event(const ros2_medkit::fault_detection::FaultEventRecord & event);

  /// Callback for an event relayed from a peer's stream. Runs on that peer
  /// proxy's reader thread.
  void on_peer_event(const StreamEvent & event);

  /// Resolved owning entity for a fault. Populates the ``x-medkit`` SOVD
  /// payload-extension object on outgoing SSE events.
  struct EntityContext {
    std::string type;
    std::string id;
  };

  /// Buffered queue entry. ``entity`` is resolved at enqueue time so a
  /// discovery refresh between enqueue and stream-out cannot retroactively
  /// flip the entity reported to consumers.
  struct QueuedEvent {
    uint64_t id;
    ros2_medkit::fault_detection::FaultEventRecord event;
    std::optional<EntityContext> entity;
    /// Name of the peer this event was relayed from; empty when this gateway
    /// saw the fault on its own graph. Part of the supersede key, because the
    /// same fault code raised on two gateways names two different faults and
    /// coalescing them would erase one of the two.
    std::string peer;
    /// The peer's own event payload, with `x-medkit.peer` added, ready to go
    /// out as the `data:` line. Empty for a local event. Carried verbatim
    /// rather than round-tripped through a FaultEvent message, so a field the
    /// peer sends that this gateway's schema does not name survives the hop.
    std::string relayed_payload;
  };

  /// Per-connection delivery cursor. Lets the buffer tell "nobody is owed this
  /// event" from "a live client has not read it yet", so ring-buffer rotation
  /// is no longer reported as client backpressure.
  struct ClientCursor {
    uint64_t last_delivered{0};
    /// Newest id taken out of the buffer for this client. Ahead of
    /// last_delivered while a batch is being written: evicting an event of that
    /// batch loses nothing, since the client still gets it.
    uint64_t last_collected{0};
    /// False when the client asked for the local graph only (see has_pending_locked).
    bool relay_peers{true};
    /// Events evicted before this client was sent them, not yet reported to it.
    std::size_t unreported_drops{0};
  };

  /// Outcome of one eviction pass, reported outside the queue lock.
  struct EvictionStats {
    std::size_t dropped{0};
    std::size_t coalesced{0};
    std::size_t slow_clients{0};
  };

  /// Trim the buffer back to kMaxBufferedEvents. Caller holds queue_mutex_.
  EvictionStats evict_to_capacity_locked();

  /// Highest event id already delivered to every live client; empty when no
  /// live client is attached. Caller holds queue_mutex_.
  std::optional<uint64_t> delivered_watermark_locked() const;

  /// Oldest buffered entry whose state a later entry of the same record (fault
  /// code and owner, from the same peer) supersedes.
  /// With `updates_only` set, only fault_updated entries qualify (erasing them
  /// cannot erase a status transition). Entries carrying auto_cleared_codes
  /// are never chosen: that correlation payload exists nowhere else. Caller
  /// holds queue_mutex_.
  std::deque<QueuedEvent>::iterator find_superseded_locked(bool updates_only);

  /// True when the buffer holds an event newer than last_event_id that this
  /// client is entitled to. With `relay_peers` false, events relayed from a
  /// peer do not count: the client asked for the local graph only, so waking
  /// its loop for one would spin it against events it will never send. Caller
  /// holds queue_mutex_.
  bool has_pending_locked(uint64_t last_event_id, bool relay_peers) const;

  /// Record a successful write for this client. Caller holds queue_mutex_.
  void note_progress_locked(const std::shared_ptr<ClientCursor> & cursor, uint64_t delivered_id);

  /// Buffer one event, evict down to capacity and report what that cost.
  /// Shared by the local subscription and the peer relay so both take the same
  /// path through the replay buffer.
  void enqueue(QueuedEvent queued);

  /// Format a fault event as SSE message
  static std::string format_sse_event(const QueuedEvent & queued);

  /// The stream_reset frame. For a client that cannot resume, `id:` is a cursor
  /// this run can honour: max(oldest buffered - 1, newest lost id), which is
  /// above the oldest buffered event when a victim was dropped from the middle.
  /// For a connected client it is the client's own cursor. `reason` is
  /// `id_unknown` or `events_evicted`. `dropped` is how many events the client
  /// lost, left out when 0 (not known for a client that reconnects).
  static std::string format_reset_frame(uint64_t resume_id, const std::string & reason, std::size_t dropped = 0);

  /// Resolve the record's owning entity when the event arrives: the app whose
  /// scope holds the owner (``faults::AppSourceIndex``), else the external
  /// component that does. A buffered event keeps this answer on replay, even
  /// after discovery drops the entity. ``std::nullopt`` when no entity owns it.
  std::optional<EntityContext> resolve_entity_context(const ros2_medkit::fault_detection::FaultRecord & fault) const;

  HandlerContext & ctx_;
  std::shared_ptr<SSEClientTracker> client_tracker_;

  /// Owned source of each cached app, for resolve_entity_context.
  mutable faults::AppSourceIndex app_sources_;

  /// Relays the peers' fault streams into this one on an aggregating gateway.
  /// Always constructed; it opens nothing when this gateway has no peers.
  std::unique_ptr<PeerFaultRelay> peer_relay_;

  /// Event queue for broadcasting to clients
  mutable std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<QueuedEvent> event_queue_;

  /// First id of this run, random in [1, kMaxFirstEventId] (see
  /// draw_first_event_id). Ids are compared only with this run's own first,
  /// newest and newest lost id; an earlier run's cursor is unknown here
  /// whatever its value, except with odds of about events / 2^52.
  const uint64_t first_event_id_;

  /// Monotonically increasing event ID for Last-Event-ID support
  std::atomic<uint64_t> next_event_id_;

  /// Newest id the buffer has removed for good (rotated out, or dropped under
  /// pressure). A client resuming below it missed that event. Coalescing does
  /// not count: the superseded update's newer state is still buffered.
  /// Guarded by queue_mutex_.
  uint64_t newest_lost_id_{0};

  /// Shutdown flag for clean termination
  std::atomic<bool> shutdown_flag_{false};

  /// Live delivery cursors, one per streaming connection. Guarded by queue_mutex_.
  std::vector<std::shared_ptr<ClientCursor>> clients_;

  /// Total events genuinely lost while owed to a live client (superseded
  /// transitions included). Surfaced via WARN logs on the first loss and then
  /// at a fixed cadence (kDropLogEveryN) so operators notice client lag
  /// without flooding the logger.
  std::atomic<std::size_t> dropped_events_{0};

  /// Total fault_updated events evicted because a newer event for the same
  /// fault code was buffered. Not a loss: the client still converges on the
  /// right state and no transition is erased.
  std::atomic<std::size_t> coalesced_events_{0};

  /// Keepalive interval used by the streaming loop
  std::chrono::milliseconds keepalive_interval_;

  /// Delivery from the fault event source; empty on a host without a fault
  /// manager. Last data member, so it ends before the members its callback uses.
  FaultEventSubscription fault_subscription_;

  /// Maximum events to buffer (for reconnecting clients)
  static constexpr size_t kMaxBufferedEvents = 100;

  /// Emit a WARN log every Nth dropped event to keep observability without
  /// log spam under sustained backpressure.
  static constexpr std::size_t kDropLogEveryN = 10;

  /// Keepalive interval in seconds
  static constexpr int kKeepaliveIntervalSec = 30;
};

}  // namespace handlers
}  // namespace ros2_medkit_gateway
