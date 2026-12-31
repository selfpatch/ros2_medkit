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

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include "ros2_medkit_gateway/core/condition_evaluator.hpp"
#include "ros2_medkit_gateway/core/http/stream_ids.hpp"
#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"
#include "ros2_medkit_gateway/core/transports/data_item_source.hpp"
#include "ros2_medkit_gateway/core/transports/topic_subscription_transport.hpp"
#include "ros2_medkit_gateway/core/trigger_store.hpp"

namespace ros2_medkit_gateway {

// Forward declarations
class LogManager;

/// Error categories for trigger create/update operations.
enum class TriggerError { ValidationError, CapacityExceeded, PersistenceError, NotFound, SubscribeFailed };

/// Typed error returned by TriggerManager::create() and update().
struct TriggerCreateError {
  TriggerError code;
  std::string message;
};

/// Request to create a new trigger.
struct TriggerCreateRequest {
  std::string entity_id;
  std::string entity_type;          ///< "apps", "components", "areas", "functions"
  std::string resource_uri;         ///< "/api/v1/apps/sensor/data/temperature"
  std::string collection;           ///< Parsed from resource_uri: "data"
  std::string resource_path;        ///< Parsed: "temperature"
  std::string resolved_topic_name;  ///< Full ROS 2 topic (e.g. "/sensor/temperature"), empty if unresolved
  std::string path;                 ///< JSON Pointer: "/data"
  std::string condition_type;       ///< "OnChange", "LeaveRange", etc.
  nlohmann::json condition_params;  ///< e.g. {"lower_bound":20, "upper_bound":30}
  std::string protocol = "sse";
  bool multishot = false;
  bool persistent = false;
  std::optional<int> lifetime_sec;
  std::optional<nlohmann::json> log_settings;
};

/// Configuration for TriggerManager behavior.
struct TriggerConfig {
  int max_triggers = 1000;
  std::string on_restart_behavior = "reset";  ///< "reset" or "restore"
  /// Collections this gateway does not serve (see ResourceSwitches). A stored
  /// trigger on one is not restored, and is left in the store as it is, so it
  /// comes back once the resource is served again.
  std::set<std::string, std::less<>> off_collections;
};

/// Central coordinator for triggers.
///
/// Owns trigger lifecycle (CRUD), subscribes to ResourceChangeNotifier for
/// resource change events, evaluates conditions using ConditionRegistry,
/// keeps each trigger's event log for its SSE streams, and manages entity hierarchy
/// matching and persistence via TriggerStore.
class TriggerManager {
 public:
  /// Construct the trigger manager.
  ///
  /// @param notifier      Resource-change notifier the manager subscribes to.
  /// @param conditions    Registry of condition evaluators (OnChange, etc.).
  /// @param store         Persistence store for trigger metadata + state.
  /// @param config        Capacity + on-restart behaviour.
  /// @param topic_transport Optional transport used to register data-trigger
  ///                      topic subscriptions. When null the manager retains
  ///                      its CRUD/dispatch behaviour but never subscribes
  ///                      (useful in tests that don't need topic routing).
  /// @param data_source   Optional source for data triggers that have no topic. With a transport and a source, a
  ///                      trigger whose topic is known uses the transport and every other data trigger uses the
  ///                      source. With a source alone, every data trigger uses it.
  TriggerManager(ResourceChangeNotifier & notifier, ConditionRegistry & conditions, TriggerStore & store,
                 const TriggerConfig & config, std::shared_ptr<TopicSubscriptionTransport> topic_transport = nullptr,
                 std::shared_ptr<DataItemSource> data_source = nullptr);
  ~TriggerManager();

  // Non-copyable, non-movable (owns trigger state and notifier subscription)
  TriggerManager(const TriggerManager &) = delete;
  TriggerManager & operator=(const TriggerManager &) = delete;
  TriggerManager(TriggerManager &&) = delete;
  TriggerManager & operator=(TriggerManager &&) = delete;

  // --- CRUD -----------------------------------------------------------------

  /// Create a new trigger. Validates condition type and params.
  tl::expected<TriggerInfo, TriggerCreateError> create(const TriggerCreateRequest & req);

  /// Get a trigger by ID.
  std::optional<TriggerInfo> get(const std::string & trigger_id);

  /// List all triggers for the entity of `entity_type` ("apps", "components",
  /// "areas", "functions") and `entity_id`.
  std::vector<TriggerInfo> list(const std::string & entity_type, const std::string & entity_id);

  /// Update a trigger's lifetime.
  tl::expected<TriggerInfo, TriggerCreateError> update(const std::string & trigger_id, int new_lifetime);

  /// Remove a trigger. Returns true if found and removed.
  bool remove(const std::string & trigger_id);

  // --- SSE synchronization --------------------------------------------------

  // Every event of a trigger gets the trigger's next stream id when it fires
  // and goes into the trigger's event log, which keeps the newest
  // kMaxPendingEventsPerTrigger. Each reader keeps its own cursor (the id of
  // the last event it read), so every SSE stream of a trigger gets every
  // event, and no reader takes an event from another.

  /// An event of a trigger's stream, with its stream id.
  struct StreamEvent {
    uint64_t id;
    nlohmann::json frame;
  };

  /// What a reader at a cursor has not read yet.
  struct StreamRead {
    /// Events after the cursor that the log no longer holds.
    uint64_t lost{0};
    /// Events after the cursor that it holds, oldest first.
    std::vector<StreamEvent> events;
  };

  /// The cursors a reader can resume from without loss: from `lowest` (the
  /// id just below the oldest event the log holds) to `newest` (the newest
  /// event's id, or the id just below the first one before any event).
  /// `first` is the id just below the first event the trigger fired in this
  /// run: a cursor from `first` to `lowest` is one of this run, behind the
  /// log. `delivered` is the newest id any stream sent (mark_delivered); it
  /// can be below `lowest` when the log dropped events no stream sent.
  struct StreamCursorRange {
    uint64_t first;
    uint64_t lowest;
    uint64_t newest;
    uint64_t delivered;
  };

  /// Where a new stream starts reading.
  struct StreamStart {
    /// The stream reads after this id. read_stream_events reports the events
    /// after it that the log dropped as `lost`.
    uint64_t cursor;
    /// The client sent a Last-Event-ID that is not an id of this trigger in
    /// this run (an earlier run, or not an id). The cursor is then the newest
    /// event and the events the client missed are unknown.
    bool unknown_id{false};
  };

  /// Cursor of a new stream. Without `last_event_id` it starts after the
  /// newest event any stream sent, so events that fired while no stream was
  /// open reach the next one. A `last_event_id` of this run resumes after
  /// that id, also one the log has dropped events after. nullopt if the
  /// trigger does not exist.
  std::optional<StreamStart> open_stream(const std::string & trigger_id,
                                         const std::optional<std::string> & last_event_id);

  /// Block until the trigger has an event after `cursor`, it stops being
  /// active, or the manager shuts down (true), or until timeout (false).
  bool wait_for_stream_event(const std::string & trigger_id, uint64_t cursor, std::chrono::milliseconds timeout);

  /// Events after `cursor`. nullopt if the trigger does not exist.
  std::optional<StreamRead> read_stream_events(const std::string & trigger_id, uint64_t cursor);

  /// See StreamCursorRange. nullopt if the trigger does not exist.
  std::optional<StreamCursorRange> stream_cursor_range(const std::string & trigger_id);

  /// A stream sent the events up to `id` (see StreamCursorRange::delivered).
  void mark_delivered(const std::string & trigger_id, uint64_t id);

  /// The newest event's stream id (StreamCursorRange::newest). Ids start at a
  /// random point for each trigger in each run (see draw_first_stream_id), so
  /// a cursor from an earlier run is unknown here. nullopt if the trigger
  /// does not exist.
  std::optional<uint64_t> newest_stream_id(const std::string & trigger_id);

  /// wait_for_stream_event and the next event after the trigger's own reader
  /// cursor, for an in-process reader (tests) that has no cursor of its own.
  /// The cursor starts at the trigger's creation. SSE streams keep their own.
  bool wait_for_event(const std::string & trigger_id, std::chrono::milliseconds timeout);

  /// Check if a trigger is active (exists, not terminated, not expired).
  bool is_active(const std::string & trigger_id);

  /// Read the next event after the trigger's own reader cursor (see
  /// wait_for_event) and move the cursor past it. Returns nullopt if no event.
  std::optional<nlohmann::json> consume_pending_event(const std::string & trigger_id);

  /// The TriggerEventFrame that reports lost events: `timestamp` (now) and
  /// `error` {error_code vendor-error, vendor_code x-medkit-events-lost,
  /// message}, no `payload`.
  static nlohmann::json events_lost_frame(const std::string & message);

  /// Capacity of a trigger's event log (TriggerState::kMaxPendingEvents).
  static constexpr size_t kMaxPendingEventsPerTrigger = 100;

  // --- Callbacks ------------------------------------------------------------

  /// Callback invoked when a trigger is removed.
  using OnRemovedCallback = std::function<void(const std::string & trigger_id)>;
  void set_on_removed(OnRemovedCallback callback);

  // --- Lifecycle ------------------------------------------------------------

  /// Shut down - wakes all waiting threads and marks all triggers inactive.
  void shutdown();

  /// Load persistent triggers from the store (on gateway restart).
  ///
  /// Runs once, while the gateway is being constructed, and returns how many
  /// triggers it put back. Nothing retries it, so a trigger that is not
  /// restored here is absent for the life of the process.
  size_t load_persistent_triggers();

  // --- Hierarchy matching ---------------------------------------------------

  /// Function that returns descendant entity IDs for a given parent.
  using EntityChildrenFn =
      std::function<std::vector<std::string>(const std::string & entity_id, const std::string & entity_type)>;

  /// Set the entity hierarchy resolver. Called by GatewayNode after cache is available.
  void set_entity_children_fn(EntityChildrenFn fn);

  /// Decides from the change payload whether a change concerns a trigger's
  /// entity. Arguments: trigger entity type ("apps", ...), trigger entity id,
  /// change value.
  using CollectionScopeFn =
      std::function<bool(const std::string & entity_type, const std::string & entity_id, const nlohmann::json & value)>;

  /// Route changes on `collection` by `fn` alone: a change reaches a trigger iff
  /// `fn` accepts it; the change's entity id and the entity hierarchy are not
  /// consulted. GatewayNode sets it for "faults", where ownership follows the
  /// record's owner, and for "logs", where it follows the logger name in the
  /// entry.
  void set_collection_scope_fn(const std::string & collection, CollectionScopeFn fn);

  /// Items an entity lists in a collection, oldest first, or nullopt while
  /// they cannot be listed: the entity is not in the cache or the listing
  /// failed. nullopt keeps the replay pending. Arguments: entity type
  /// ("apps", ...), entity id.
  using RestoreReplayFn = std::function<std::optional<std::vector<nlohmann::json>>(const std::string & entity_type,
                                                                                   const std::string & entity_id)>;

  /// A trigger restored on `collection` evaluates, once, the items `fn` lists
  /// when its entity is first in the cache, and then skips live changes whose
  /// value "id" it replayed. Changes that arrived before discovery reach it
  /// this way. Set before load_persistent_triggers(); GatewayNode sets it for
  /// "logs".
  void set_restore_replay_fn(const std::string & collection, RestoreReplayFn fn);

  /// Set the LogManager for trigger log_settings integration.
  /// Called by GatewayNode after both TriggerManager and LogManager are available.
  /// The marker entry a firing writes reaches every notifier subscription but
  /// this manager's, so it fires no trigger. This holds because GatewayNode
  /// creates one TriggerManager per notifier.
  void set_log_manager(LogManager * log_manager);

  /// Resolves a resource_path to a full ROS 2 topic name for the entity of
  /// `entity_type` ("apps", "components", "areas", "functions") and
  /// `entity_id`. Returns the topic name, or empty string if unresolvable.
  using ResolveTopicFn = std::function<std::string(const std::string & entity_id, const std::string & entity_type,
                                                   const std::string & resource_path)>;

  /// Set the topic name resolver. Called by GatewayNode after cache is available.
  void set_resolve_topic_fn(ResolveTopicFn fn);

  /// Operator-facing warning sink (transport-agnostic; GatewayNode wires it to
  /// the ROS logger). Used when deferred resolution gives up on a trigger.
  using WarnLogFn = std::function<void(const std::string & message)>;
  void set_warn_log_fn(WarnLogFn fn);

  /// How long deferred resolution keeps retrying after the trigger's entity has
  /// been discovered before giving up, and how long it waits for an entity that
  /// has never been discovered before saying so once. Default 60 s; tests
  /// shrink it to exercise both paths.
  void set_unresolved_timeout(std::chrono::seconds timeout);

  /// Retry resolving data triggers whose topic names were unknown at creation.
  /// Called periodically (today: from the rclcpp adapter's retry tick) so
  /// that triggers stuck without a topic name get a chance to subscribe.
  void retry_unresolved_triggers();

  // --- Entity existence check (for orphan sweep) ----------------------------

  /// Function that checks whether an entity still exists in the discovery cache.
  using EntityExistsFn = std::function<bool(const std::string & entity_id, const std::string & entity_type)>;

  /// Set the entity existence checker. Called by GatewayNode after cache is available.
  void set_entity_exists_fn(EntityExistsFn fn);

  /// Remove triggers whose entities no longer exist in discovery.
  ///
  /// Two-phase approach to avoid deadlock: collect orphaned IDs under lock,
  /// then call remove() (which re-acquires triggers_mutex_) outside the lock.
  void sweep_orphaned_triggers();

 private:
  /// Per-trigger runtime state.
  ///
  /// Threading: most fields require `mtx` for read/write access. Exceptions:
  ///   - `info.entity_id` and `info.entity_type` are immutable after creation
  ///     and safe to read without `mtx` (e.g. in matches_entity()).
  ///   - `active` is atomic and can be read/written without `mtx`.
  ///   - `entity_seen` is atomic and can be read/written without `mtx`.
  struct TriggerState {
    TriggerInfo info;
    nlohmann::json previous_value;
    bool has_previous_value{false};
    std::mutex mtx;
    std::condition_variable cv;
    std::atomic<bool> active{true};
    /// Whether this gateway has ever found the trigger's entity in discovery.
    ///
    /// The orphan sweep removes a trigger whose entity is missing, and for a
    /// trigger created through the API the entity was validated to exist, so
    /// missing can only mean gone: true is the right starting point. A trigger
    /// restored from the store is the exception - the process that created it
    /// is not this one, so until discovery reports the entity, missing means
    /// "not discovered yet" and there is nothing to conclude.
    std::atomic<bool> entity_seen{true};
    /// The newest kMaxPendingEvents events, oldest first. Guarded by mtx.
    std::deque<StreamEvent> events;
    static constexpr size_t kMaxPendingEvents = kMaxPendingEventsPerTrigger;
    std::atomic<uint64_t> event_counter{0};
    /// Stream id of the newest event, random per trigger and run. Guarded by
    /// mtx.
    uint64_t newest_stream_id{draw_first_stream_id() - 1};
    /// Id just below the first event (StreamCursorRange::first).
    const uint64_t first_stream_cursor{newest_stream_id};
    /// Newest id a stream sent (StreamCursorRange::delivered). Guarded by mtx.
    uint64_t delivered_stream_id{newest_stream_id};
    /// Cursor of wait_for_event / consume_pending_event. Guarded by mtx.
    uint64_t reader_cursor{newest_stream_id};
    /// Restored trigger whose restore replay has not run. Read without `mtx`
    /// by the sweep; the replay clears it under `mtx`.
    std::atomic<bool> replay_pending{false};
    /// Value ids the restore replay evaluated.
    std::unordered_set<std::string> replayed_ids;
  };

  /// The trigger's state, or nullptr if it does not exist. Takes triggers_mutex_.
  std::shared_ptr<TriggerState> find_state(const std::string & trigger_id) const;

  /// Generate the next trigger ID.
  std::string generate_id();

  /// Build a dispatch key from collection and entity_id.
  static std::string dispatch_key(const std::string & collection, const std::string & entity_id);

  /// Add a trigger to the dispatch index.
  void add_to_dispatch_index(const std::string & trigger_id, const std::string & collection,
                             const std::string & entity_id);

  /// Remove a trigger from the dispatch index.
  void remove_from_dispatch_index(const std::string & trigger_id, const std::string & collection,
                                  const std::string & entity_id);

  /// Check if a change concerns the trigger's entity: by the collection's scope
  /// function when one is set, otherwise by direct or hierarchy id match.
  bool matches_entity(const TriggerState & state, const ResourceChange & change) const;

  /// Whether the trigger's entity is in discovery, by the entity-exists function.
  bool entity_exists(const TriggerState & state) const;

  /// Evaluate `value` against the trigger's condition and queue an event when
  /// it fires. Caller holds state.mtx. nullopt when the trigger's path does not
  /// resolve in `value` or its condition type has no evaluator.
  std::optional<bool> evaluate_locked(TriggerState & state, const nlohmann::json & value);

  /// What the entity lists for a restore replay, read without state.mtx: the
  /// replay function calls into a plugin (get_logs) or the cache.
  struct ReplayFetch {
    bool no_replay_fn{false};                          ///< The collection has no replay: just end the pending replay.
    std::optional<std::vector<nlohmann::json>> items;  ///< nullopt: the entity is not in the cache yet.
  };
  ReplayFetch fetch_restore_replay(const TriggerState & state);

  /// The I/O a replay leaves to do once state.mtx is released.
  struct ReplayOutcome {
    std::string trigger_id;
    std::string entity_id;
    std::optional<nlohmann::json> log_settings;
    std::string condition_type;
    std::string resource_uri;
    size_t log_entries{0};  ///< One marker per item that fired
    std::optional<nlohmann::json> saved_state;
    bool persist_terminated{false};
  };

  /// Run the pending restore replay from @p fetch. Caller holds state.mtx; the
  /// I/O goes into @p outcome for finish_restore_replay(). Returns true when a
  /// one-shot trigger fired and ended. A replay another caller already ran is skipped.
  bool replay_restored_locked(TriggerState & state, const ReplayFetch & fetch, ReplayOutcome & outcome);

  /// The log markers and store writes of a replay. Caller holds no state.mtx.
  void finish_restore_replay(const ReplayOutcome & outcome);

  /// Check if a trigger has expired.
  bool is_expired(const TriggerState & state) const;

  /// Format a system_clock time_point as ISO 8601 string.
  static std::string to_iso8601(const std::chrono::system_clock::time_point & tp);

  /// Clean up an expired trigger: remove from dispatch index and triggers_ map.
  /// Caller must NOT hold triggers_mutex_ or state->mtx.
  void cleanup_expired_trigger(const std::string & trigger_id, const std::shared_ptr<TriggerState> & state);

  /// Callback for ResourceChangeNotifier.
  void on_resource_change(const ResourceChange & change);

  // Dependencies (non-owning)
  ResourceChangeNotifier & notifier_;
  ConditionRegistry & conditions_;
  TriggerStore & store_;
  TriggerConfig config_;

  // Our notifier subscription
  NotifierSubscriptionId notifier_sub_id_{0};

  // Main storage
  mutable std::mutex triggers_mutex_;
  std::unordered_map<std::string, std::shared_ptr<TriggerState>> triggers_;

  // Secondary index for O(1) dispatch: "collection:entity_id" -> set of trigger IDs
  std::unordered_map<std::string, std::unordered_set<std::string>> dispatch_index_;

  // ID generation
  std::atomic<uint64_t> next_id_{1};

  // Shutdown flag
  std::atomic<bool> shutdown_flag_{false};

  // Removal callback
  OnRemovedCallback on_removed_;

  // Hierarchy resolver and per-collection scope functions
  mutable std::mutex hierarchy_mutex_;
  EntityChildrenFn entity_children_fn_;
  std::unordered_map<std::string, CollectionScopeFn> collection_scope_fns_;
  std::unordered_map<std::string, RestoreReplayFn> restore_replay_fns_;

  // Data trigger topic transport (shared, optional). The adapter side owns
  // the rclcpp resources; the manager only stores per-trigger handles.
  std::shared_ptr<TopicSubscriptionTransport> topic_transport_;

  // Data trigger item source (shared, optional). Handles live in topic_handles_ with the topic ones.
  std::shared_ptr<DataItemSource> data_source_;

  // Per-trigger live subscription handles. Destruction of a handle
  // unsubscribes the underlying topic; the manager removes entries from
  // this map on remove()/cleanup_expired_trigger() so the dtor side-effect
  // ties subscription lifetime to trigger lifetime. Guarded by triggers_mutex_.
  std::unordered_map<std::string, std::unique_ptr<TopicSubscriptionHandle>> topic_handles_;

  // LogManager for log_settings integration (non-owning, optional)
  LogManager * log_manager_{nullptr};

  // Entity existence checker (for orphan sweep)
  mutable std::mutex entity_exists_mutex_;
  EntityExistsFn entity_exists_fn_;

  // Deferred resolution for data triggers whose topic was not discoverable when
  // the trigger entered this process - created through the API before the topic
  // existed, or restored from the store. Periodically retried via
  // retry_unresolved_triggers().
  struct UnresolvedTrigger {
    std::string trigger_id;
    std::string entity_id;
    std::string entity_type;
    std::string resource_path;
    std::chrono::steady_clock::time_point created_at;
    /// When this gateway first found the trigger's entity in discovery, empty
    /// until then. The give-up budget runs from this instant, not from
    /// created_at: an entity that has never been discovered has not failed to
    /// resolve, it has simply not been reported yet, which is the same
    /// distinction TriggerState::entity_seen draws for the orphan sweep. Tying
    /// both to that one signal is what makes the subscription attempt live
    /// exactly as long as the trigger record does.
    std::optional<std::chrono::steady_clock::time_point> entity_seen_at;
    /// Whether the "entity still undiscovered" notice has been emitted for this
    /// trigger. Retrying for an entity that has never been seen is correct and
    /// unbounded, so it is reported once - an unbounded wait nobody is told
    /// about is the same dead alarm as a silent give-up.
    bool waiting_reported{false};
  };
  std::vector<UnresolvedTrigger> unresolved_data_triggers_;  // guarded by triggers_mutex_
  ResolveTopicFn resolve_topic_fn_;                          // guarded by triggers_mutex_
  WarnLogFn warn_log_fn_;                                    // guarded by triggers_mutex_
  std::chrono::seconds unresolved_timeout_{60};              // guarded by triggers_mutex_
};

}  // namespace ros2_medkit_gateway
