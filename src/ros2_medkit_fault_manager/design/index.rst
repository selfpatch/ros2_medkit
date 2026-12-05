ros2_medkit_fault_manager
=========================

This section contains design documentation for the ros2_medkit_fault_manager project.

Architecture
------------

The following diagram shows the relationships between the main components of the fault manager.

.. plantuml::
   :caption: ROS 2 Medkit Fault Manager Class Architecture

   @startuml ros2_medkit_fault_manager_architecture

   skinparam linetype ortho
   skinparam classAttributeIconSize 0

   title ROS 2 Medkit Fault Manager - Class Architecture

   package "ROS 2 Framework" {
       class "rclcpp::Node" {
           +create_service()
           +get_logger()
           +now()
       }
   }

   package "ros2_medkit_msgs" {
       class "msg::Fault" {
           +fault_code: string
           +severity: uint8
           +description: string
           +first_occurred: Time
           +last_occurred: Time
           +occurrence_count: uint32
           +status: string
           +reporting_sources: string[]
       }

       class "srv::ReportFault" {
           +Request: fault_code, severity, description, source_id
           +Response: success, message
       }

       class "srv::ListFaults" {
           +Request: filter_by_severity, severity, statuses
           +Response: faults[]
       }

       class "srv::ClearFault" {
           +Request: fault_code
           +Response: success, message
       }
   }

   package "ros2_medkit_fault_manager" {

       class FaultManagerNode {
           + get_storage(): FaultStorage&
       }

       class CaptureThreadPool {
           +enqueue(fault_code) : EnqueueOutcome
           +shutdown()
           +dropped_captures() : uint64_t
           -workers_ : vector<thread>
           -queue_ : deque<Job>
           -priority_of_ : PriorityFn
       }

       enum QueueFullPolicy {
           kRejectNewest
           kDropOldest
       }

       package "core (no ROS)" {
           class FaultManagerCore {
               + report(report): ReportOutcome
               + clear(code, skip_correlation_auto_clear): ClearOutcome
               + list(query): ListOutcome
               + get(code): FaultDetail
               + record_transition(...): void
               + tick(wall_now_ns): void
           }

           class EventSink <<interface>> {
               + publish(event): void
           }

           class CaptureHooks <<interface>> {
               + capture_now(code): CaptureResult
               + on_prefailed(code): void
               + on_cleared(code): void
               + on_healed(code): void
           }

           class WallClock <<interface>> {
               + now_ns(): int64
           }

           class LogSink <<interface>> {
               + log(level, logger, message): void
           }

           class FaultManagerConfig <<struct>> {
               + validate(): vector<ConfigNotice>
           }
       }

       package "ROS adapter" {
           class RosEventSink
           class RosCaptureHooks
           class SystemWallClock
           class RosLogSink
       }

       abstract class FaultStorage <<interface>> {
           + {abstract} report_fault(): bool
           + {abstract} list_faults(): vector<Fault>
           + {abstract} get_fault(): optional<Fault>
           + {abstract} clear_fault(): bool
           + {abstract} size(): size_t
           + {abstract} contains(): bool
       }

       class InMemoryFaultStorage {
           + report_fault(): bool
           + list_faults(): vector<Fault>
           + get_fault(): optional<Fault>
           + clear_fault(): bool
           + size(): size_t
           + contains(): bool
       }

       class FaultState <<struct>> {
           + to_msg(): Fault
       }
   }

   ' Relationships

   ' Inheritance
   FaultManagerNode -up-|> "rclcpp::Node" : extends
   InMemoryFaultStorage -up-|> FaultStorage : implements

   ' Composition
   FaultManagerNode *-down-> FaultManagerCore : owns
   FaultManagerCore --> EventSink : publishes events
   FaultManagerCore --> CaptureHooks : requests captures
   FaultManagerCore --> WallClock : reads
   FaultManagerCore --> LogSink : logs
   FaultManagerCore *-down-> FaultStorage : owns
   FaultManagerCore ..> FaultManagerConfig : built from
   RosEventSink -up-|> EventSink
   RosCaptureHooks -up-|> CaptureHooks
   SystemWallClock -up-|> WallClock
   RosLogSink -up-|> LogSink

   FaultManagerNode --> CaptureThreadPool : enqueues capture jobs

   ' InMemoryFaultStorage contains FaultStates
   InMemoryFaultStorage o-right-> FaultState : contains many

   ' FaultState converts to message
   FaultState ..> "msg::Fault" : converts to

   ' Node uses service types
   FaultManagerNode ..> "srv::ReportFault" : handles
   FaultManagerNode ..> "srv::ListFaults" : handles
   FaultManagerNode ..> "srv::ClearFault" : handles

   @enduml

Main Components
---------------

1. **FaultManagerNode** - The main ROS 2 node that provides fault management services
   - Extends ``rclcpp::Node``
   - Provides the ROS 2 services for fault reporting, querying, and clearing, and delegates them to ``FaultManagerCore``
   - Validates input parameters (fault_code, severity, source_id)
   - Logs fault lifecycle events at appropriate severity levels

2. **FaultStorage** - Abstract interface for fault storage backends
   - Defines the contract for fault storage implementations
   - Enables pluggable storage backends (in-memory, persistent, distributed)
   - Future implementations can be added in Issue #8: Fault Persistence Options

3. **InMemoryFaultStorage** - Thread-safe in-memory implementation of FaultStorage
   - Uses ``std::map`` keyed by ``fault_code`` for O(log n) lookups
   - Protected by ``std::mutex`` for concurrent service request handling
   - Aggregates reports from multiple sources into single fault entries
   - Implements severity escalation (higher severity overwrites lower)
   - Tracks occurrence counts and all reporting sources

4. **FaultState** - Internal representation of a fault entry
   - Maps directly to ``ros2_medkit_msgs::msg::Fault`` via ``to_msg()``
   - Uses ``std::set`` for reporting_sources to ensure uniqueness
   - Tracks first and last occurrence timestamps
   - Manages fault status lifecycle with debounce (PREFAILED -> CONFIRMED -> CLEARED)

5. **CaptureThreadPool** - Bounded worker pool for snapshot capture
   Under a fault storm the node enqueues capture jobs into a bounded ``CaptureThreadPool``
   (``pool_size`` workers draining a ``queue_depth``-bounded queue) rather than spawning one
   thread per fault. The bounded queue bounds memory, and the destructor joins the pool before
   rosbag teardown.

   Each job's priority comes from ``RosbagRetention::capture_priorities``, read when a worker picks
   a job and when a full queue chooses its victim: one call per decision with every code it
   compares, so one decision uses one policy snapshot. A worker runs the highest priority,
   FIFO among equals. A full queue drops the lowest, the incoming job included; the full-queue policy
   (``reject_newest``/``drop_oldest``) picks the newest or the oldest among equal lowest priorities.
   ``EnqueueOutcome`` names the dropped code and the priority the decision used; the node logs one
   WARN per drop, not throttled. The reads run outside the queue mutex on a copy of the pending
   jobs. Each job carries a unique sequence number, and a decision applies only when the pending
   jobs are unchanged after the read; else the read repeats, and after ``kMaxPriorityReads`` (3)
   that decision is FIFO with one DEBUG line. ``enqueue`` runs in the core's capture hook, so its
   reads run under the core mutex, like the storage writes of a report; a worker's reads hold no
   core lock. Without valid rules every priority is 0: FIFO and the policy alone.

6. **FaultManagerCore** - ROS-free report, clear, list, get and tick logic (``core/fault_manager_core.hpp``)

   - Owns the storage, the audit log, the correlation engine and the threshold resolvers built by
     ``build_core_parts()`` from a validated ``FaultManagerConfig``
   - Runs ``report``, ``clear``, ``list``, ``get``, ``list_for_entity``, ``record_transition`` and ``tick``
     under one internal mutex
   - Reaches everything outside the core through ``EventSink`` (fault events), ``CaptureHooks``
     (``capture_now``), ``WallClock`` and ``LogSink``. ``EventSink`` and ``CaptureHooks`` run inside the mutex and must not
     call back into the core. ``LogSink::log`` is called from several threads and must be thread-safe
   - Has no timer: ``tick(wall_now_ns)`` runs the auto-confirmation job (every second) and the
     correlation cleanup (every ``correlation.cleanup_interval_sec``) when they are due
   - Built as the static library ``fault_manager_core`` from ``cmake/fault_manager_core.cmake``
     (plain CMake, no ament)

7. **ROS adapter** - what stays in ``FaultManagerNode`` and ``ros2/``

   - The nine services and the ``FaultEvent`` publisher
   - Wall timers that call ``tick`` with the wall clock
   - ``CaptureThreadPool``, ``SnapshotCapture`` and ``RosbagCapture``, reached from the core through
     ``ros2::RosCaptureHooks``
   - ``ros2::RosEventSink``, ``ros2::SystemWallClock`` and ``ros2::RosLogSink`` implement the core
     interfaces. ``ros2/fault_msg_conversions.hpp`` converts between the neutral
     ``ros2_medkit::fault_detection`` types (``ros2_medkit_fault_detection/fault_types.hpp``) and the
     messages

Plain-CMake Build
~~~~~~~~~~~~~~~~~

``cmake/fault_manager_core.cmake`` builds the core with plain CMake. The ament build includes it, and
so does ``scripts/check_cores_without_ros``. The file needs CMake 3.16, C++17, SQLite3, OpenSSL,
nlohmann_json and yaml-cpp, plus libpqxx 7.5 and libpq with ``POSTGRES_SUPPORT``. It finds
``fault_types.hpp`` at ``../ros2_medkit_fault_detection/include``, so the package directories must stay
side by side. The target is not installed or exported. The ROS node implements the four core
interfaces and calls ``tick``. The check supplies its own implementations, builds the core on
Ubuntu 20.04 with gcc 9 and checks that the result links no ROS library.

Services
--------

~/report_fault
~~~~~~~~~~~~~~

Reports a new fault or updates an existing one.

- **Input validation**: fault_code and source_id cannot be empty, event_type must be valid
- **Event types**: FAILED (fault detected) or PASSED (fault condition cleared)
- **Debounce**: FAILED events decrement counter, PASSED events increment counter
- **Aggregation**: Same fault_code from different sources creates a single fault entry
- **Severity escalation**: Fault severity is updated if a higher severity is reported
- **Request queue**: Holds ``report_fault_queue_depth`` requests (default 100) until the executor
  reads them. The default service QoS holds 10. A reporter has one request in flight per fault code,
  so one reporter can fill the queue alone. Past the depth the middleware drops requests without an
  answer. FaultReporter sends a dropped request again. graph_watchdog and the gateway's fault
  triggers report again on their next tick while the condition holds. The OPC UA plugin reports
  once per alarm transition, so for it a dropped report is lost. A FaultReporter request that
  waits longer than ``ack_timeout_sec`` is sent again while the first copy is still in the queue,
  and the manager processes both.
- **Returns**: ``accepted=true`` if event was processed

~/list_faults
~~~~~~~~~~~~~

Queries faults with optional filtering.

- **Status filter**: Filter by status (PREFAILED, PREPASSED, CONFIRMED, HEALED, CLEARED); defaults to CONFIRMED
- **Severity filter**: When ``filter_by_severity=true``, returns only faults of specified severity
- **Returns**: List of ``Fault`` messages matching the filter criteria

~/clear_fault
~~~~~~~~~~~~~

Clears (acknowledges) a fault by setting its status to CLEARED.

- **Input validation**: fault_code cannot be empty
- **Idempotent**: Clearing an already-cleared fault succeeds
- **Returns**: ``success=true`` if fault existed, ``success=false`` if not found

Design Decisions
----------------

Thread Safety
~~~~~~~~~~~~~

All ``FaultStorage`` public methods acquire a mutex lock to ensure thread safety
when handling concurrent service requests. This is essential since ROS 2 service
callbacks may execute on different threads.

Fault Aggregation
~~~~~~~~~~~~~~~~~

Multiple reports of the same ``fault_code`` (from same or different sources) are
aggregated into a single fault entry. This provides:

- **Deduplication**: Prevents fault flooding from repeated reports
- **Source tracking**: Identifies all sources reporting the same fault
- **Occurrence counting**: Tracks how many times a fault was reported

Severity Escalation
~~~~~~~~~~~~~~~~~~~

When a fault is re-reported with a higher severity, the stored severity is updated.
This ensures the fault reflects the worst-case condition. Severity levels are ordered:
``INFO(0) < WARN(1) < ERROR(2) < CRITICAL(3)``.

Status Lifecycle (Debounce Model)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Faults follow an AUTOSAR DEM-style debounce lifecycle:

- **PREFAILED**: Debounce counter < 0 but above confirmation threshold (fault trending towards confirmation)
- **PREPASSED**: Debounce counter > 0 but below healing threshold (fault trending towards healing)
- **CONFIRMED**: Debounce counter <= confirmation threshold (e.g., -3). Fault is active and verified.
- **HEALED**: Debounce counter >= healing threshold (if healing enabled). Fault resolved by PASSED events.
- **CLEARED**: Fault manually acknowledged via ClearFault service

FAILED events decrement the debounce counter (towards confirmation).
PASSED events increment the debounce counter (towards healing).
CRITICAL severity bypasses debounce and confirms immediately.

The counter is always clamped to ``[confirmation_threshold, healing_threshold]`` so a long run of
one-sided events cannot push it out to the integer limits and delay the opposite transition.

CONFIRMED and HEALED are *latched* (hysteresis): once reached, the status holds until the counter
walks all the way to the opposite threshold. So PREFAILED/PREPASSED depend on the counter sign, but
a CONFIRMED or HEALED fault keeps its status while the counter is between the thresholds - a single
opposite-direction event cannot flip it. One consequence is a re-confirmation delay: a fault that
becomes active again is not back in the default (CONFIRMED-only) list until the counter has fallen by
up to ``healing_threshold - confirmation_threshold`` events. During that window ``last_occurred``
still reflects the activity; ``occurrence_count`` does not, because it counts the edge that started
the occurrence, not every report within it.

Thresholds must satisfy ``confirmation_threshold < 0 <= healing_threshold`` (``healing_threshold == 0``
means heal on a single PASSED event); the node validates the
merged per-entity and per-fault-code config at startup, logs a warning, and falls back to safe
defaults if not. When healing is disabled for a code, any HEALED row of that code left by a
previous (healing-enabled) run is reclassified to CLEARED once at startup so it does not behave
inconsistently under the latch. The code's own ``healing_enabled`` decides, and the global value
applies when the code does not set one. Entity overrides are not used, because a stored fault
belongs to its code and can have several sources. ``core::reclassify_stale_healed`` returns the
reclassified codes, and the node hands each to ``RosbagRetention::on_startup_reclassified``.

Rosbag Black-Box Recording
~~~~~~~~~~~~~~~~~~~~~~~~~~

``RosbagCapture`` is a single-writer black box: one ring buffer, one open bag writer and
one post-fault window per fault manager. Everything below follows from that.

Subscriptions feed a ``std::deque`` of serialised messages, pruned to ``duration_sec`` of
history and to ``max_buffer_mb`` of RAM. Pruning is driven by message arrival, not by a
timer, and each arrival prunes the whole deque by age - so a single topic going quiet is
pruned like anything else, while a system where *everything* goes quiet keeps its last
window buffered rather than silently losing the final messages before it died.

On confirmation the whole buffer is moved out in one step and written to a new bag. If
``duration_after_sec > 0`` the writer stays open and the state machine enters the
post-fault window: ``recording_post_fault_`` is set, a one-shot timer is armed, and from
that point incoming messages bypass the buffer and are written straight to the open bag.
When the timer fires (or ``stop()`` runs first), the recording is finalised: the writer
closes and one metadata row is stored per fault the recording covers.

.. plantuml::

   @startuml
   skinparam backgroundColor transparent
   state "Buffering" as BUF
   state "Post-fault window" as POST
   state "Finalising" as FIN

   [*] --> BUF : start()
   BUF --> POST : confirm, buffer non-empty\n(flush + keep writer open)
   BUF --> POST : confirm, buffer EMPTY\n(post-fault-only bag)
   BUF --> BUF : confirm, duration_after_sec == 0\n(flush, close, store row)
   POST --> POST : confirm inside the window\n(attach, share the bag)
   POST --> FIN : timer expires / stop()
   FIN --> BUF : rows stored, writer closed
   @enduml

The window boundary
"""""""""""""""""""

The interesting transition is the second one. The branch is on the buffer, not on window
history: a confirmation that finds nothing buffered opens a post-fault-only recording,
whatever emptied the buffer.

Right after a window finalises the buffer is empty as far as the capture's own message
flow goes: the flush that opened the recording drained it, and every message published
during the window went into that bag instead of back into the buffer. A fault confirming
in that gap - typically the next fault of the same burst - therefore has no pre-fault
history to write.

Two things qualify "empty". A message arriving between the drain and the guard being
published is still buffered, and more importantly the broad topic modes (``all``,
``auto``, ``entity``) subscribe to ``/fault_manager/events``: reporting a fault publishes
an event there, so on a real fault manager the act of reporting refills the buffer, and
the boundary case belongs mainly to a narrowed capture - ``explicit``, a topic list,
``config``, or a broad mode excluding that topic. ``test_rosbag_boundary_scope.test.py``
excludes it for exactly this reason, and says so.

It is not the only one. A fault confirming before anything has been published on a
captured topic - at startup, or with ``lazy_start`` - finds the same empty buffer and gets
the same post-fault-only bag, with no window having closed beforehand.

Before, ``flush_to_bag()`` returned an empty path and the confirmation was abandoned with
a warning: no bag, no metadata row, no retry, and every later retrieval for that fault
failed permanently. Now the empty buffer is distinguished from a write failure, and it
opens a recording anyway - a post-fault-only bag. Because it is the ordinary post-roll
state machine, attachment, entity scoping, auto-cleanup and quota accounting all behave
as for any other recording.

Two states stay deliberately empty-handed:

- ``duration_after_sec == 0``: there is no window to record into and no history to write,
  so the fault gets no bag.
- an I/O failure (unwritable ``storage_path``, unusable storage backend): no post-roll is
  opened on top of it, so no row is ever stored for a bag that does not exist.

``flush_to_bag()`` reports ``kOk`` / ``kEmptyBuffer`` / ``kIoError`` rather than one
overloaded empty-string return, and the writer-open block lives in ``open_bag_writer()``
so it can run without any buffered messages.

Handing a recording over
""""""""""""""""""""""""

Confirmations run on the capture pool and the post-fault timer runs on the executor. The
node-level rosbag mutex serialises confirmations against each other but not against the
timer, so ``post_fault_timer_mutex_`` is the only thing ordering the two - and clearing
the recording guard is precisely the signal that lets the next confirmation open a bag of
its own. Everything that belongs to the recording therefore changes hands inside one
critical section: the guard, the start time and the writer. Releasing the guard first and
reaching for ``writer_mutex_`` afterwards leaves a gap in which the incoming confirmation
installs its writer and the outgoing finalise then destroys it, after which the new
recording writes through a null pointer - every message dropped - and still stores a row
for the empty bag it produced. The writer is *closed* only after all three of
``post_fault_timer_mutex_``, ``capture_topics_mutex_`` and ``writer_mutex_`` are released,
once it is exclusively the finalise's own, because flushing a bag is real I/O. It is not
closed unsynchronised, though. It is closed under a different lock, and that lock exists
for a reason that has nothing to do with this class's state.

Closing a bag, and the lock that is not the data lock
"""""""""""""""""""""""""""""""""""""""""""""""""""""

``~Writer`` can unload the storage plugin's shared library and ``open()`` loads it, and the
state both touch is **process-global**: ``class_loader`` keeps one registry of loaded
libraries keyed by library path, so every writer of a given format shares one
``rcutils_shared_library_t`` no matter which thread, which ``RosbagCapture`` or which
``FaultManagerNode`` created it. A close racing an open puts two threads into ``dlclose``
on the same handle. The winner closes it and zeroes the struct; the loser's ``dlclose``
reports "shared object not open" and then calls the now-null ``allocator.deallocate``,
and the process dies in ``rcutils_unload_shared_library`` with the instruction pointer at
zero. Reproduced outside this package with threads doing nothing but open/close loops on
one format: four threads x 200 iterations failed in 20 of 20 runs on ``mcap`` and in 20 of
20 on ``sqlite3``, so it belongs to neither backend and to no single instance.

An instance member cannot serialise process-global state, so the lock is a file-scope
``plugin_mutex()`` in ``rosbag_capture.cpp``, held across a writer's construction, its
``open()`` and its destruction, on every path that has one: both finalise paths,
``discard_active_writer()``, the destructor, and the storage-backend probe that every
capture runs while it is being constructed. ``open()`` is inside the lock deliberately -
the constructor reaches no loader, the open is what loads the plugin, and a lock around
construction and destruction alone still let failures through. The mutex is leaked on
purpose (a ``new std::mutex`` that is never deleted): a static mutex destroyed during
static destruction, while another thread is closing a bag, reopens the very window it
exists to close. With it, the same loops ran 0 failures in 112000 operations on each
backend.

It is deliberately **not** ``writer_mutex_``. That lock is taken by ``message_callback()``
for every message of a post-roll and by the flush loop for every buffered message, so
charging a close to it would stall the capture's own write path for the length of a flush
plus a ``metadata.yaml`` write. Keeping the close off the data lock was the original
design's call, and the cost it avoided is real; what it left unpaid was safety. Measured on
one workstation, single-threaded: a close costs about 0.37 ms for a bag with no messages
(200 samples) and about 1.1 ms for one holding 256 MB, the ring buffer's default RAM cap,
split at the default 50 MB per file (12 samples). A recording opening at that moment waits
behind that. The figure is small because closing flushes to the page cache and writes
``metadata.yaml``; it does not ``fsync``, so slow or synchronous storage will cost more.

The resulting order is ``node rosbag mutex -> post_fault_timer_mutex_ ->
{capture_topics_mutex_, writer_mutex_}`` plus ``plugin_mutex() -> writer_mutex_``, with
``buffer_mutex_`` never held across another lock. ``plugin_mutex()`` is taken in three
shapes: alone, to destroy a writer already moved out of ``active_writer_``; alone, across a
probe writer's construction, ``open()`` and destruction in ``default_storage_probe()``,
which never touches ``active_writer_`` at all; or as the outer of the pair in
``open_bag_writer()``. No path takes it while holding a lock of this class. That is what
fixes the shape every destruction site shares - move the writer out of ``active_writer_``
under ``writer_mutex_``, release ``writer_mutex_``, then destroy under ``plugin_mutex()``.
Resetting in place under ``writer_mutex_`` would add the reverse edge and deadlock against
a concurrent ``open_bag_writer()``. That cycle is reachable precisely because the close sits
outside ``post_fault_timer_mutex_``: a confirmation running at the same time is not held at
the attach check, so it can be inside ``open_bag_writer()`` holding the plugin lock while
the finalise holds ``writer_mutex_`` and asks for it. Moving the close back inside
``post_fault_timer_mutex_`` would remove the cycle and reintroduce the stall the design
declines to pay for. Paths that take the capture-topics or writer locks on their own release
each before taking the next, so no other reverse edge exists and the order is acyclic.

Honest durations
""""""""""""""""

``RosbagFileInfo::duration_sec`` is the span the recording was open, tracked from the
timestamp of its oldest written message (or from the moment the writer opened, for a
post-fault-only bag). Both storage paths used to hardcode the configured windows, which
made a post-fault-only bag and a bag flushed from a half-filled buffer both claim a full
pre-fault window.

The span is measured on the **monotonic** clock, not the wall clock that timestamps
messages: a wall clock that steps backwards mid-window turns an elapsed time negative,
and the duration is then reported as zero. Message ages necessarily start out as wall-clock
differences, so a flush converts the history it found into a monotonic origin once and
measures forward from there. That conversion is capped at how long the capture has been
running - no bag can hold more history than that - because a clock step between buffering a
message and flushing it would otherwise land in the figure in full.

Measurement stops when the writer leaves ``message_callback``'s reach, inside the handover
critical section. Closing the bag flushes it and writes ``metadata.yaml``, and the size
walk recurses the directory; both scale with the bag and the storage, and neither adds a
message. Charging them to the recording would inflate a stored ``duration_sec`` without
bound on slow storage.

It is a recording span, not a content span. A post-fault-only window during which nothing
was published still reports its window: that statement is more useful to an operator than
a zero indistinguishable from a broken artifact, and it is the only definition every path
can produce without timestamping each message inside the post-roll write path, which runs
under ``writer_mutex_`` in the hot path. Because the buffer is pruned only on arrival, the
span can also legitimately exceed ``duration_sec + duration_after_sec``.

If the metadata row cannot be stored, the bag is discarded rather than kept: retrieval is
keyed by fault code and quota accounting enumerates rows, so a bag with no row would
occupy disk that nothing can find and nothing can evict. When the outcome of the commit is
unknown (``kInDoubt``, PostgreSQL only), the bag is kept: its row may be stored.

Known interval: between the empty-buffer flush and the moment the recording guard is
published, the writer is being created - directory creation plus a storage-backend open.
Messages arriving in that interval take the buffering path rather than the new bag, so a
post-fault-only recording can miss its first few milliseconds. They are not lost; they
stay in the ring buffer and serve the next fault as pre-history.

Rosbag storage primitive
""""""""""""""""""""""""

``FaultStorage::apply_rosbag_changes(RosbagChangeSet)`` changes the rosbag rows of every backend
in one transaction: ``insert`` upserts on ``(fault_code, file_path)``, ``remove`` drops links, and
``remove_recordings`` drops every link of a recording id. It applies no per-fault cap and never
unlinks a file. ``RosbagApplyResult::orphaned_paths`` lists each path whose last link the call
removed, once, so the caller decides what happens to the directory. A throw leaves every row as
it was: ``BEGIN IMMEDIATE`` in SQLite, one ``run_in_transaction`` in PostgreSQL, a copy swapped in
under the mutex in memory. One exception: PostgreSQL throws ``RosbagCommitInDoubt`` when libpqxx
does not know the outcome of the commit (``pqxx::in_doubt_error``, for example a connection lost
during ``COMMIT``). The rows may then be either way, and the call is not retried. SQLite and memory
never throw it. A store in doubt returns ``StoreResult::kInDoubt``, and ``RosbagCapture`` keeps the
bag and logs one warning.

A set must not insert and remove the same link, directly or through ``remove_recordings`` of an
inserted row's recording id. The call throws ``std::invalid_argument`` before it changes a row.
With that rule, applying a set twice leaves the same rows and the second call returns no
orphaned paths.

It is the only write of the rosbag rows. The retention below makes every decision on top of it.

Rosbag retention
""""""""""""""""

``core::RosbagRetention`` holds every rosbag retention decision, each under one retention mutex
except ``capture_priorities``:

- ``store``: drops the rows of codes whose delete generation moved since they joined the
  recording (see below) and of faults the storage holds as cleared with a deleting clear
  (``clear_deletes``) or as healed with a deleting heal (``heal_deletes``), applies the per-fault cap in the same change set as the insert,
  then the quota. One hold covers all three, so a clear finds the store either before its check
  or after its quota step. One store reads each distinct fault once (``fault_facts``, a cache per
  decision) and uses that read for the clear default, the cap and the rank.
  The cap of a fault code is its rule's ``max_bags`` in ``kConfigured``, resolved with the fault's
  current severity, and ``max_bags_per_fault`` otherwise. ``0`` means no cap. With ``keep_first``
  and a cap of 2 or more the first link of the code (the oldest stored link, in the backends' order
  ``created_at_ns`` then insertion, read before the change) is never a cap loser, so an incoming row
  that upserts it does not make another link first. ``keep_first`` with a cap below 2 is ignored, with
  one warning per fault code and store. A fault that cannot be read is not capped in that store and
  keeps its row, with one warning per fault and store, also when the clear default read it first. A
  new row that loses the cap is not inserted, and its directory is removed like any other the cap
  frees. Without rules (``RetentionMode::kUnconfigured``) the quota
  evicts the oldest recordings first. With rules (``kConfigured``) the store decides everything
  before it applies anything: it predicts the total after the insert and the cap (the sum per path
  of the largest row, the storage's own rule), picks the recordings the new one may evict, and
  applies the insert, the cap and the evictions only when it fits. A recording that does not fit
  after every allowed eviction follows ``over_quota``: ``keep`` stores it over the limit,
  ``drop`` returns ``kDroppedOverQuota`` with nothing applied and the caller removes the bag.
  The quota is enforced when a new recording is stored: if the per-fault cap removes every new
  row (only when the new recording is older than the stored ones, after a backward clock step),
  nothing is evicted in that store.
  In degrade (``kDegraded``) there is no eviction for the quota: a new recording that does not
  fit after the cap is dropped. A path the storage already holds (an upserted link) is never
  dropped.
- ``admits_new_recording``: the open-time check. ``RosbagCapture`` asks it where a new recording
  is about to start, before the ring buffer is flushed. It runs in degrade and for a fault whose
  rule says ``over_quota: drop``. It refuses when the stored bytes, less what the cap frees for the
  fault and what the fault's rank may evict, plus the payload bytes of recordings that are closed
  but not stored yet (kept in memory by ``RosbagCapture``, so no file system walk) and the
  estimated size of the recording (the buffered bytes times ``1 + duration_after_sec /
  duration_sec``), exceed the quota. The pending term is an estimate of the payload without container
  and metadata overhead, and the retention counts a pending recording only while no stored row
  names its path. The store still decides with the measured size. A refusal leaves the
  ring buffer in place. The size is an estimate: a recording that grows past it in its post-roll is
  dropped at the store. What the cap frees is computed with the triggering fault code's ``max_bags``
  and ``keep_first``: the codes that join the recording later are not known when it opens.
- ``recording_priority``: the priority of a stored recording.
- ``recording_priorities``: the priority of each of several recordings. One read of the rosbag rows
  and one read per distinct fault code, however many recordings.
- ``recording_list_facts``: for ``ListRosbags``, the priority and ``deletable`` of each of several
  recordings, from the same reads: one read of the rosbag rows, one read per distinct fault code.
  ``deletable`` is the status rule of ``decide_delete``: every linked fault stored and CLEARED or
  HEALED. It leaves out the scope and the protection.
- ``decide_delete(recording_id, scope_fault_codes)`` and ``delete_recording(rows)``: the two halves
  of ``DeleteRosbag``, see below.
- ``on_fault_cleared``, ``on_fault_healed`` and ``on_startup_reclassified``: one status change of a
  fault, in one hold of the mutex, and the only decision of it. Each decides with the private
  ``clear_deletes`` (the ``on_cleared`` of the fault's rule in ``kConfigured`` when the rule sets it,
  else ``auto_cleanup`` and a ``max_bags`` of 1), ``heal_deletes`` (the ``on_healed`` of the rule in
  ``kConfigured``, never otherwise), or an explicit ``on_cleared: delete`` for the startup
  reclassification, where the clear default does not apply. ``clear_deletes`` and ``heal_deletes``
  also serve the store's ``row_still_wanted``. A deleting change sets ``RemovalOutcome::deletes``,
  advances the code's delete generation and removes every row of the code, with
  ``RemovalReason::kCleared`` or ``kHealed``. Only with valid rules (``kConfigured``) the decision
  reads the fault; a fault that cannot be read then: nothing is removed, one WARN, an empty outcome.
  Without valid rules (``kUnconfigured``, ``kDegraded``) the clear default is decided without a read,
  and the heal and the startup reclassification keep. ``RosbagCapture`` calls the first two from the
  clear and heal hooks; the node calls the third for each code ``reclassify_stale_healed`` returns,
  and posts the directories to the retention worker.
- ``delete_generation``: the code's delete generation, read by ``RosbagCapture`` when a code joins a
  recording.
- ``forget_recording``: removes the rows of a recording whose directory is gone, for the node's
  startup storage check, ``GetRosbag`` and ``ListRosbags``. The node builds the retention also with
  rosbag capture off, so this cleanup runs then too.
- ``sweep_expired(now_ns)``: one pass of the age sweep. It returns at once unless ``kConfigured``
  and ``RetentionPolicy::sweeps()`` (a level sets a ``max_age_sec`` key above 0). Otherwise it reads
  ``get_all_rosbag_files`` and ``get_all_faults`` once each, and removes in one change set the link of
  every row whose fault's age is over the limit of the fault's status in its rule (resolved with the
  fault's current severity). The age is ``now_ns - last_occurred_ns``, saturated at the int64 bounds
  and compared in whole seconds (``age_exceeds``), so a negative age never expires and no limit is
  converted to ns. A row whose fault the storage does not hold is not aged. It returns the
  directories the change orphaned, each with ``RemovalReason::kAgeActive``, ``kAgeHealed`` or
  ``kAgeCleared`` (the reason of the path's first removed link), and the number of links removed. A
  read or apply failure logs one WARN and returns nothing; ``RosbagCommitInDoubt`` logs one WARN that
  the outcome is unknown and returns nothing, so a committed removal leaves the directory without a
  row, as in the store path. It does not advance a delete generation: the age of a fault whose
  recording is still in flight was just restarted by its FAILED report.
- ``evict_one_for_space(new_recording_id)``: one removal step of the free-space floor. It loads the
  policy snapshot once; from it come the limit and the order. The limit is the priority of
  ``new_recording_id`` (``stored_recording_priority``, from its rows), or none when the id is empty (the
  periodic pass); a new recording no row names any more ends the step with ``kNoCandidate``. It reads
  ``get_all_rosbag_files`` once, ranks every recording whose priority is at most the limit in the
  eviction order below, picks the first one that is not ``new_recording_id``, or that one when it is
  the only candidate, and removes every link of it in one change set. It returns a ``SpaceStep``: ``kRemoved`` with the directory
  (``RemovalReason::kFreeSpace``), ``kNoCandidate`` when no candidate is left, or ``kFailed``. A read
  or apply failure logs one WARN and returns ``kFailed``; ``RosbagCommitInDoubt`` logs one WARN that
  the outcome is unknown and returns ``kFailed``, so the directory stays. It never reads the free
  space: that is a file system call.
- ``has_space_candidate_for_fault(fault_code)``: the same choice without the removal, for the open-time
  floor check, with the priority of the fault's rule (0 unless ``kConfigured``) as the limit, both from
  one policy snapshot. A failed read answers true and logs one WARN.
- ``capture_priorities(fault_codes)``: the priorities of captures in the capture queue, without the
  retention mutex, so a capture pick does not wait behind a store, a floor pass or a sweep that
  holds it during its storage calls. It loads the policy snapshot once with ``std::atomic_load``,
  reads each fault with one ``get_fault`` and resolves its rule with the fault's severity. 0 unless
  ``kConfigured``, for a fault that cannot be read and for one that does not exist. It logs nothing
  and never throws.

**Delete generation.** A recording closes on the executor and is stored later on the store worker,
so a fault can heal or be cleared, and fail again, between the two. The status at the store then
says nothing about the delete action in between. ``RosbagRetention`` keeps, under its mutex, a
counter per fault code that each deleting clear, heal and startup reclassification advances. A code
reads it when it joins a recording: ``RosbagCapture::on_fault_confirmed`` reads it before the
attach and before the open, so the primary and every attached code carry the value they read. The
values travel with the recording (``ClosedRecording::delete_generations``, and the inline store
path), and ``store`` drops the row of a code whose counter moved since; a recording that keeps no
row is discarded (``kAllFaultsCleared``). The map holds one entry per code that ever had a delete
action and is looked up only by code. A code that joins after the delete action keeps its row,
unless the store finds its fault still HEALED or CLEARED with delete: the capture of a confirmation
runs on the capture pool, so it can join after a heal that came later than the confirmation.

``RosbagCapture::on_fault_cleared`` and ``on_fault_healed`` run in the core's hooks, under the core
mutex. Each calls the retention's operation once; it is the only decision of the change. Only when
the outcome says ``deletes`` it takes ``post_fault_timer_mutex_`` to detach the code from an
in-flight recording, releases it, and posts the directories to the retention worker. With valid
rules, a fault the retention cannot read is not detached and loses nothing. ``!enabled`` returns
early; ``auto_cleanup`` is only the clear default.

``core::RetentionPolicy`` (``core/retention_policy.*``, no ROS types) parses the
``snapshots.rosbag.retention.*`` parameters, flattened by the node into a map of keys relative to the
prefix, and resolves the rule of a fault code and severity field by field: fault code, the first
matching pattern of ``pattern_order``, severity, defaults, built-in; each ``max_age_sec`` key
resolves on its own. ``parse`` reports every error and every shifted key (a key with more segments
than the grammar allows; only a ``max_age_sec`` key takes one more, for its status).

At the start of the constructor the node reads each parameters file rcl lists for the process and the node
twice: with ``rcl_parse_yaml_file``, the loader it used, and with ``core::read_params_file`` (yaml-cpp, no
ROS types), which produces the parameter names of each node section the way a correct loader does. The
sections that apply come from ``rclcpp::parameter_map_from`` with the node's full name, each section offered
alone. ``core::find_differences`` compares, per applying section, the loader's names with the file's as
sets, and counts a name the loader produced twice as moved. Any difference, or a shifted retention key, makes the constructor throw, so the process exits
with code 1, also with rosbag capture off.

The node declares each retention override as a dynamically typed parameter with its own value, and
``min_free_disk_mb`` and ``sweep_interval_sec`` with the parser's defaults when they are not given. It
keeps the keys given at startup or changed since (``retention_given_``): only these reach the parser, so
the two default declarations do not configure the retention.

**Runtime changes.** ``FaultManagerNode::on_retention_params_set`` is the node's one on-set parameter
callback (handle ``retention_params_handle_``), registered last in the constructor. It passes every name
outside ``snapshots.rosbag.retention.``. It refuses a ``PARAMETER_NOT_SET`` value: rclcpp would undeclare
the dynamically typed parameter. It refuses a set that holds retention names and other names: a callback
rclcpp runs after it (the ``use_sim_time`` check) could refuse the others after this one published.
Otherwise it builds the current values of the kept keys (``get_parameter``)
and the candidate with the change applied, parses both with ``RetentionPolicy::parse`` and refuses the set
when the candidate has an error the current values do not have, with those errors as the reason. rclcpp
calls it before it stores the value and Humble has no post-set callback, so the side effects run here
after every check passed: a valid candidate is published with ``RosbagRetention::set_policy`` and one
``retention change`` job is posted to the retention worker; a change that ends degrade arms the retention
timer, which clears ``ROSBAG_RETENTION_CONFIG_INVALID`` on the executor. The callback makes no storage and
no file system call. With rosbag capture off it validates and logs that the rules are not used.

The job, ``apply_retention_change``, compares the new state with ``applied_retention_``, the state whose
caps and status actions it last applied in full (the startup state at first; read and written only on
the worker). It reads the rosbag rows and the faults once. For each stored fault code it compares
``RosbagRetention::cap_under`` under both states, with the fault's severity, and passes every code whose
cap went down to ``RosbagRetention::trim_to_caps`` (the store's cap path, ``cap_changes``, with the codes
and no new row, in one change set; reason ``kCap``). For each stored fault in CLEARED or HEALED whose
``deletes_under`` went from keep to delete it calls ``core.run_locked`` with
``RosbagRetention::apply_status_action_if_current``, which re-reads the fault under the core mutex and acts
as the status change, the delete generation advanced, only while the fault is still in that status. The
lock order is core -> retention -> storage, as for a clear from the service. Only when the periodic job
starts, or ``RetentionPolicy::same_passes`` finds a changed max age, floor or interval, it sets the
periodic job with the new interval and runs one sweep and one floor pass (``run_retention_passes``); when
the periodic job stops, it clears it. ``periodic_interval_sec_`` holds the interval set on the worker, so
a later change back to the applied rules still resets it after a failed job. A failing pass logs its own
WARN; a failed part (caps, status actions, sweep, floor) then makes the job log one summary WARN naming
the parts not applied and keep ``applied_retention_``, so a set of the same value retries. Only a job
with no failure sets ``applied_retention_`` and logs ``Rosbag retention change applied``.

The capture queue (``capture_priorities``), the open-time checks (``admits_new_recording``,
``RosbagCapture::floor_admits_recording``), the floor pass (``RosbagCapture::floor_bytes()``, read once
per pass) and the periodic job (``run_retention_passes``) read the snapshot ``set_policy`` publishes, so a
change reaches them without a copy to refresh.

An invalid retention configuration degrades the node: the policy stays unset and the node reports
``ROSBAG_RETENTION_CONFIG_INVALID`` through ``FaultManagerCore::report``. The core calls
``CaptureHooks::on_confirmed`` when a fault moved to CONFIRMED (a report after its re-read, or the tick), not
gated by muting or the capture cooldown: the node records the request and arms a wall timer, which
re-reports. When the re-read of a FAILED report fails the core calls ``on_confirm_candidate`` instead and the timer
reads that fault's status first. A successful clear of the own fault, or of a root cause that auto-clears it,
drops both. The timer is created cancelled and runs on the
executor thread only while something is pending: the flag, or the startup report or clear that the core
has not accepted yet.

The report and the clear of the own faults go through ``report_own_fault``, ``ensure_own_fault`` and
``clear_own_fault``, which take the fault code (the first two also the description). Both own faults
record nothing.

**Startup storage check.** ``FaultManagerNode::check_rosbag_storage_at_startup()`` runs once in the
constructor, after the retention and the worker and before the startup reclassification and the
services, also with rosbag capture off, so its result is known before any rule removes a row. It reads ``get_all_rosbag_files`` once, keeps one directory
per recording id and checks each with ``std::filesystem::exists`` outside the retention mutex; an
error of that call counts as neither found nor missing (``look_up_directory``), so it is not
forgotten, does not make the storage available, and is protected when the storage is unavailable.
``GetRosbag`` and ``ListRosbags`` treat a failed lookup the same way: not served, not removed, no
recovery. It logs ``rosbag storage check: rows=<n>
recordings=<n> missing=<n> available=<true|false>`` at DEBUG. A directory found, or no rows: each
missing recording goes through ``forget_recording``, its directories are posted to the retention
worker, and a ``ROSBAG_STORAGE_UNAVAILABLE`` of an earlier start is cleared. Rows but no directory:
``unavailable_recordings_`` takes every recording id and the node passes them to
``RosbagRetention::protect_recordings``, nothing is removed, one ERROR names the effective storage
path and the row count, and the fault is reported. A failed read logs one WARN and sets nothing. The
report or clear runs in the first own-fault pass of the constructor; one the core does not accept
stays pending for the own-fault timer, and a successful clear of the fault drops a pending report.

``unavailable_recordings_`` lives on the executor thread. While it is not empty, ``GetRosbag`` and
``ListRosbags`` do not call ``forget_recording`` for a missing directory. ``ListRosbags`` reads it
once per call, so the call that finds a directory keeps the rows it found missing. Either handler
calls ``recorded_directory_found(recording_id)`` for each existing directory; only an id in the set
empties it, calls ``RosbagRetention::release_recordings`` and clears the fault at once, arming the
own-fault timer when the core does not accept the clear, so a recording stored while the storage is
unavailable never ends that state.

**Protected recordings.** ``protect_recordings`` and ``release_recordings`` set and drop, under the
retention mutex, the recording ids no removal decision of ``RosbagRetention`` removes: the age sweep,
``evict_one_for_space`` and ``has_space_candidate_for_fault`` (through ``space_candidates``), the quota eviction
(``decide_quota`` and ``evict``; the total still counts their sizes, ``admits_new_recording`` does
not count them as evictable, and when the oldest-first store stays over the quota with protected
bytes, its WARN names those bytes instead of saying the new recording alone exceeds it), the cap (``cap_changes`` neither counts nor removes them, and takes ``keep_first``'s first recording from
the rows it counts; ``decide_quota`` and ``space_candidates`` take it for the eviction order from
``first_paths``, which skips them too), the status
actions (``on_status_change``: heal, clear, startup reclassification; the delete generation still
advances) and ``forget_recording``. ``decide_delete`` refuses a protected recording with
``kStorageUnavailable``: its directory is on a disk that is not mounted and would stay with no row.
A decision skips their rows and, while a set is held, logs
``<decision>: skipped <n> protected rosbag row(s)`` once at DEBUG.

**A client delete.** ``FaultManagerNode::handle_delete_rosbag`` (``~/delete_rosbag``,
``DeleteRosbag.srv``) runs three steps on the executor:

1. ``decide_delete`` under the retention mutex reads the recording's rows and each linked fault once:
   ``kNotFound`` when no row has the id or none of ``scope_fault_codes`` is still linked (a clear or
   a sweep may have removed the only link the gateway's scope rests on), ``kStorageUnavailable`` when
   a read fails, a linked fault is not stored (no path deletes a fault record, so only a failed read
   gets there) or the recording is protected, ``kFaultActive`` with those codes when a linked
   fault is neither CLEARED nor HEALED, else ``kDelete`` with the rows and the linked codes.
2. ``FaultManagerCore::record_rosbag_deleted`` under the core mutex reads each linked fault and
   appends one ``rosbag_deleted`` event per code with ``FaultAuditLog::append_all``, in one
   transaction. The event is written before the rows go: it records the decision. A failed fault
   read, or with ``audit_log.fail_closed`` a failed append, answers ``storage_unavailable`` and
   nothing is deleted. Without ``fail_closed`` a failed append is logged and counted as a dropped
   write, and the delete goes on.
3. ``delete_recording`` under the retention mutex removes, in one change set, the decided rows still
   stored (``kNotFound`` when none is left), and the node posts the freed directory to the retention
   worker with ``RemovalReason::kClientDelete``, logged ``Recording removed: <recording_id>
   (DELETE)``. ``RosbagCommitInDoubt`` answers ``storage_unavailable`` and posts nothing, so the
   directory stays, as on every other removal path.

The audit cannot run inside a hold of the retention mutex: the lock order is core mutex, retention
mutex, storage. No linked fault changes status between steps 1 and 3, because every status change
runs on the same single-threaded executor. The retention worker may remove rows meanwhile, which
step 3 handles. The callback does not wait for the directory: the removal runs on the worker after
the answer. ``ListRosbags`` fills ``deletable`` per row from ``recording_list_facts``.

The node publishes the mode and the policy once, with ``RosbagRetention::set_policy``, after it builds
the retention and before capture starts. Each decision loads that snapshot once with ``std::atomic_load``
and uses it throughout.

The rank of a recording is read from the rows as they will be after the insert and the cap:

- priority: the highest ``priority`` of the faults it links, each resolved with the fault's severity as
  stored now. A link whose fault the storage does not hold counts as severity INFO and cleared;
- ``over_quota``: that of its highest-priority fault, ``keep`` when faults of equal priority disagree;
- status: active when any linked fault is PREFAILED, PREPASSED or CONFIRMED, else healed when any is
  HEALED, else cleared.

The eviction order is priority ascending, then cleared, healed, active, then unprotected before
protected, then oldest first. A recording is protected when it is the first stored recording of at
least one of its fault codes whose rule has ``keep_first`` with a cap of 2 or more. Protection is
computed once per store from the rows before that store's changes: a recording that becomes first
because an earlier victim of the same store was removed is protected from the next store on. The
candidates are every stored recording except the new one and the paths the cap removes in the same
store, limited to a priority less than or equal to the new recording's. A read that only the rank
needs and that fails makes the store fall back to the insert and the cap alone, with ``quota_failed``.

Lock order: the caller's outer locks (the node's rosbag mutex on the inline store path and for
``delete_generation``, the core mutex on the clear and heal paths), then the retention mutex, then
the storage's own lock. Under the retention mutex only storage calls and logging run. No other lock
is taken and no file system call runs. The store worker calls the retention with no lock of
``RosbagCapture`` held and never takes the core mutex.

The retention never unlinks and logs no removal. Each call returns the directories no row names
any more, each with its recording id and the reason it was freed. Which thread removes them
depends on the path:

- Store (the store worker, or the capture pool when there is no post-fault window): the store's
  own thread removes the cap victims, a new recording that lost the cap and the quota evictions,
  once the retention mutex is released and before "Bag file created" or "Bag file completed" is
  logged. The executor never runs a store. A bag that never got a row is discarded on the same
  thread. A store in doubt (``kInDoubt``) returns no paths: the new directory stays, and a cap
  victim's directory can stay with no row when the commit was applied.
- Clear, heal, startup reclassification, stale rows and a client delete (the executor; stale rows
  also in the startup storage check): the rows go inside the service call or the constructor. The node's
  ``RetentionWorker``, one thread with a FIFO queue, removes the directories, so the clear and
  report services return before a large bag is removed.
- Age sweep (the retention worker): the periodic job calls ``sweep_expired`` with the system clock,
  then removes the returned directories on the same thread once the retention mutex is released,
  and logs ``retention sweep: now=<ns> removed=<links>`` at DEBUG. ``now`` is the time the pass
  decided with, read before ``sweep_expired``, not the time of the line.
- Free-space floor (the retention worker): ``RosbagCapture::run_floor_pass(new_recording_id)``. It measures ``std::filesystem::space(path).available`` of the nearest existing
  directory of the effective storage path (``storage_path``, or the system temp directory), never
  under the retention mutex. While the free space is below the floor it calls
  ``evict_one_for_space``, removes the returned directory on this thread and measures again; it
  stops when the floor is met or no step is left. The size a row lists is never used for the floor.
  When the step returns the new recording, the pass removes its directory and logs the drop line
  with ``min_free_disk_mb`` instead of a removal line. ``kFailed`` ends the pass with the step's WARN
  and no second read; ``kNoCandidate`` ends it below the floor with one WARN that names the floor and
  the free space. A directory whose removal fails stays with no row, and its space counts in the next
  measurement. Every
  pass ends with ``floor pass: removed=<n> free=<bytes> floor=<bytes> met=<true|false>
  source=<filesystem|test-capacity>`` at DEBUG. A failed measurement logs one WARN and ends the pass
  (``free=unknown``). For tests, ``ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE``, read with
  ``std::getenv`` when the node's capture is built, replaces the measurement: the decimal capacity in
  that file, read at each measurement, less the regular files under the storage path
  (``recursive_directory_iterator``, symlinks not followed), at least 0. The value moves with each
  removal, as on a disk that holds only the recordings, so a test sets the floor to be met after an
  exact number of removals while other writers share the disk. Standard C++ only, so the switch works
  on every POSIX target; the capture logs one WARN at startup, and ``source=test-capacity`` marks
  each pass. Two callers post or run it,
  both on the retention worker thread, so one pass runs at a time: after a store that inserted at least
  one row of its recording (``StoreOutcome::new_rows_stored``; a cap that removed every new row keeps
  nothing), the store's thread posts ``run_floor_pass(recording_id)``, and each step reads the
  recording's priority with the rules it ranks with, so a rules change while the job waits cannot pair
  an old limit with new priorities; the periodic job runs ``run_floor_pass("")`` after the age sweep. The floor comes from the policy snapshot of the retention: a ``RosbagCapture``
  built with its own retention has no policy and no floor, and in degrade there is no policy.
- Open-time floor check (the capture pool, under the node's rosbag mutex): when a recording is about
  to open, after the quota check, ``RosbagCapture::floor_admits_recording`` measures the free space.
  Below the floor it asks ``has_space_candidate_for_fault``; with no candidate the recording does not
  start and one INFO line names the floor. A fault that joins an open burst is not
  checked.

**The periodic job.** ``RetentionWorker::set_periodic(interval, job)`` gives the worker thread a
deadline one interval ahead. The thread waits on its condition variable until a job is posted, a
stop is asked, the periodic job changes, or the deadline passes. At the deadline, with the queue
empty, it runs the periodic job once and sets the next deadline one interval after the run ends, so
periods missed behind a long job give one run. Without a periodic job the wait has no deadline and
the thread does not wake on its own; ``clear_periodic()`` returns it to that state.
``drain_and_stop()`` ends the wait at once, runs the queued jobs and never the periodic job.
``Mode::kInline`` stores no periodic job: it has no thread to wait. The node sets the job last in its
constructor, only when the policy is valid and ``runs_periodic()`` (``sweeps()`` or a
``min_free_disk_mb`` above 0), with ``sweep_interval_sec``; a runtime change sets it again or clears it. The job runs the age sweep when
``sweeps()``, then the floor pass. The startup policy line ends with ``sweep: off`` or
``sweep: every <n> s`` from the same ``runs_periodic()``, then ``floor: off`` or ``floor: <n> MB``.

Every path removes a directory through ``RetentionWorker::remove_recording()``, which logs the
removal after it succeeded. No line announces a removal that has not happened yet:

- a cap victim: ``Recording removed: <recording_id> (its max_bags)``;
- a recording of a cleared fault: ``Recording removed: <recording_id> (fault cleared)``;
- a recording of a fault that healed: ``Recording removed: <recording_id> (fault healed)``;
- a recording whose last link aged out: ``Recording removed: <recording_id> (max_age_sec.active)``,
  ``(max_age_sec.healed)`` or ``(max_age_sec.cleared)``;
- a recording the free-space floor deleted: ``Recording removed: <recording_id> (min_free_disk_mb)``;
  the new recording of a post-store pass gets the drop line instead;
- a recording a client deleted (``DeleteRosbag``): ``Recording removed: <recording_id> (DELETE)``;
- a quota eviction: ``Deleted old bag '<path>' to enforce storage limit``;
- a stale row: no line, because its directory was already missing;
- a removal that failed: a WARN with the path, the reason and the error.

A removal that found no directory removed nothing and logs no line.

A clear logs ``Auto-cleanup: deleted bag file for fault '<code>'`` once, after the lines of its
recordings, when all of them are gone. It logs it at once when a sibling of the burst still holds
the bag. A heal logs ``Heal cleanup: deleted the recordings of fault '<code>'`` the same way.

The node shuts down in this order: the capture pool, then ``RosbagCapture::stop()``, which
finalizes an open post-fault window and stores it, then ``RetentionWorker::drain_and_stop()``,
which runs the removals the clear and stale-row paths posted and the floor passes the stores posted,
and lets a running sweep pass end. A ``RosbagCapture`` constructed
without a retention builds its own, with an inline worker that removes on the clearing thread.

All fault manager service callbacks run on one executor thread (``rclcpp::spin`` in
``main.cpp``). A change to a multi-threaded executor must revisit which retention decisions need
the core mutex.
