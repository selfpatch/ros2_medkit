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
           -queue_ : deque<string>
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
           + commit_status(transaction_id): CommitStatus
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
   - ``report_fault_event``, ``apply_report_batch`` and ``clear_fault`` throw ``CommitInDoubtException``
   when a commit was sent and the storage cannot tell whether it was applied.
   ``apply_report_batch`` throws ``ReportBatchInDoubtException``, which carries the results its
   transaction read
   - ``apply_report_batch``, ``clear_fault``, ``check_time_based_confirmation`` and
   ``reclassify_healed_as_cleared`` hand back the faults as their own transaction read them
   - ``commit_status(transaction_id)`` answers whether a transaction committed: committed, not
   committed, in progress or unknown. In progress means the storage ended the transaction's
   session, so a later call is final. The id comes from a ``CommitInDoubtException``. The default
   answers unknown, so a backend that never throws that exception needs no implementation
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
   thread per fault. The full-queue policy (``reject_newest``/``drop_oldest``) bounds memory,
   and the destructor joins the pool before rosbag teardown.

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

   - The eight services and the ``FaultEvent`` publisher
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
  once per alarm transition, so for it a dropped report is lost.
- **Deferred answer**: A valid report goes to the ``ReportWriter`` (see `Report Writer`_) and is
  answered after its commit. At most ``report_fault_queue_depth`` distinct reports wait; one past
  that gets no answer and its reporter sends it again.
- **Returns**: ``accepted=true`` once the report is committed; ``accepted=false`` for a validation
  error (at once) or a report the storage refuses for its content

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
- **Order**: Runs on the ``ReportWriter`` behind the reports received before it
- **Returns**: ``success=true`` if fault existed, ``success=false`` if not found, or when the
  storage stayed unavailable for ``clear_timeout_sec``; such a clear is never applied later

Design Decisions
----------------

Thread Safety
~~~~~~~~~~~~~

All ``FaultStorage`` public methods acquire a mutex lock to ensure thread safety
when handling concurrent service requests. This is essential since ROS 2 service
callbacks may execute on different threads. ``FaultManagerCore`` serialises its calls with its
own mutex. Reads and writes share one storage connection, so a read waits at most for the one
write attempt in progress. SQLite's ``begin_write()`` runs ``BEGIN IMMEDIATE`` without a busy
timeout and, when the database is busy, tries again with the mutex released until 5 s have passed;
under ``SingleAttemptWrites`` it fails at once. A PostgreSQL write after startup runs through
``run_write()``: each attempt sets ``lock_timeout`` (200 ms) and ``statement_timeout`` (2 s) in its
transaction. Under ``SingleAttemptWrites`` it tries one connection and turns a lock or statement
timeout into ``StorageUnavailableError``. Otherwise it releases the mutex for a backoff (1 ms,
doubling to 100 ms) and tries again until 5 s have passed, then throws ``StorageUnavailableError``.
A PostgreSQL read runs through ``run_in_transaction()``: one attempt with the same bounds, and a
lock or statement timeout throws ``StorageUnavailableError``. The bounds cover the schema check
that the first transaction on a new connection runs. So a PostgreSQL attempt holds the mutex at
most 200 ms for each lock it waits for, reads answer while a write is refused or backs off, and no
read waits for a retry backoff. The GetRosbag and ListRosbags deletes of stale rows try once and
leave the rows when the storage is unavailable.

``run_startup()`` sets no bound. It runs the schema creation, the near-miss trim and the
reclassification of ``HEALED`` faults before the node creates its services. The read of the highest
snapshot capture id runs through ``run_in_transaction()``: ``SnapshotCapture`` runs it at
construction and, when it failed there, at its first capture, which it skips while the read fails.

Report Writer
~~~~~~~~~~~~~

``core::ReportWriter`` owns one thread that runs every write of the fault state: reports,
``ClearFault`` and the timer ticks, in arrival order. Reads stay on the executor.

- **Batches**: The reports that arrive while a write runs form the next batch (a double buffer that
  swaps after each commit). ``FaultManagerCore::report_batch`` applies a batch in one
  ``FaultStorage::apply_report_batch`` transaction, then publishes the events, writes the audit
  records and starts the captures per report. A batch that throws leaves nothing applied,
  published or audited, with one exception: ``AuditFailClosedError`` from the audit append after
  the commit. Then the batch is stored but not all of it is announced, and the process ends with
  the batch unanswered; the reporters send those reports to the next fault manager, where they
  count once more. A clear or a tick ends a batch and runs alone. Each report keeps its
  arrival time as its event time, also when it is retried.
- **Merge**: The node passes the request's writer GUID as the client key. A report merges into
  the client's newest report of the same code when it is identical to it in all five fields
  (``fault_code``, ``event_type``, ``severity``, ``description``, ``source_id``), that report is
  not yet handed to rcl, and no clear of the code arrived after it (``cleared_after``). The newest
  report can be waiting, in flight, or written with its answer not yet handed to rcl. Its answer
  replaces the earlier one, so a job holds one answer and only the client's newest request is
  answered. Any other report is a new event, applied in arrival order: a resend that crosses a
  clear of its code, or follows a different report of the same client and code, counts again.
  Reports of different clients never merge. ``cleared_after`` is set also for a clear that is not
  applied: during a storage stall, a clear that fails at its deadline still makes the client's
  later resends count as a new event, so the fault can confirm early. No report is lost.
- **No-op PASSED**: The node answers a ``PASSED`` without the writer, after its read of the
  storage, when ``has_job()`` finds no job of its code, the core queues no write of unknown commit
  outcome (``has_queued_writes()``), and the storage holds the code as unknown or
  ``CLEARED``. Such a report does not enter the queue and writes nothing; its read runs on the
  executor and waits at most for the commit in progress. A read that fails sends it to the writer.
- **Unavailable storage**: ``StorageUnavailableError`` (SQLite busy, locked, full, I/O, cannot
  open; PostgreSQL connection lost before ``COMMIT``) leaves the batch unanswered and retries it
  after 50 ms, doubling to 1 s. The writer runs its jobs in a ``SingleAttemptWrites`` scope, so a
  storage call fails at once instead of waiting a busy timeout. One ERROR marks the start of an
  outage, with the number of waiting reports, also when the failed call only read. One INFO marks
  its end, at the next writer call that commits a write: the writer runs each job in a
  ``CommittedWrites`` scope, which SQLite marks after a transaction that took the write lock and
  PostgreSQL after one that ran an ``INSERT``, ``UPDATE`` or ``DELETE``. A call that only reads
  ends nothing, so a recovery that no write tried is not seen. A tick whose confirmation pass ran
  logs a DEBUG ``Tick done`` line on ``fault_manager.writer``, after the INFO. The same logger
  logs a DEBUG line for each queued report and clear, with the number of jobs ahead of it.
- **Commit in doubt**: ``FaultStorage::CommitInDoubtException`` is caught before
  ``StorageUnavailableError``, its base. The batch is never sent again: each report answers
  ``accepted=false``, and the core decides the batch later (see `Storage Errors`_). A clear in doubt
  comes back with ``storage_unavailable`` false, so it is not retried either.
- **Refused content**: Any other exception from a batch makes the writer write its reports one by
  one; a report that still throws answers ``accepted=false`` with an ERROR naming its fault code.
- **Clear timeout**: A clear whose outcome says ``storage_unavailable`` is retried until
  ``clear_timeout_sec`` after it arrived, then answered as failed and dropped. A clear that waits
  behind a retried batch is answered as failed at the same time. Before each job and each batch
  attempt the writer answers the queued clears whose time is up, as failed with no storage call, so
  they end no outage. So a clear answers at most one storage attempt after its deadline, also with
  several batches ahead of it.
- **Ticks**: At most one tick waits. A newer tick drops it and queues at the end, behind the
  requests that arrived before it. A tick job that throws is logged and runs again at its next due
  time. A tick that the storage refuses as unavailable logs nothing of its own: the outage's ERROR
  and INFO cover it.
- **Answers**: Written jobs keep their answers in the writer, where resends still merge, until
  ``take_answers()`` moves them out. The writer resets a canceled zero-period timer of the node;
  its callback takes the answers and sends them on the executor thread, because
  ``rcl_send_response`` must not run concurrently with ``rcl_take_request`` on the same service.
- **Stop**: A pre-shutdown callback of the context stops the writer while the executor still
  spins: the write in progress ends, and the callback waits up to 2 s until the executor has sent
  its answers (``answers_sent()``). A resend that merges meanwhile is answered with them; a report
  that merges into no job is refused (``Submit::kStopping``) and gets no answer. A batch that
  waits for a retry and every queued job get no answer. The callback is registered last in the
  constructor, so a constructor that throws leaves none behind. The destructor stops the writer
  again before the core.

Storage Errors
~~~~~~~~~~~~~~

A storage backend throws when it cannot serve a call. Every write is one transaction, with the
reads that decide it, so a refused write changes nothing. SQLite runs a write of more than one
statement, or one that a read decides, in ``BEGIN IMMEDIATE`` ... ``COMMIT`` and rolls back on a
throw; a call that will not write (a heal heartbeat for a fault that is not stored or is cleared,
a confirmation pass with nothing due) takes no write lock. The SQLite schema setup and its
migrations are one transaction too, so a startup that fails part way leaves the file as it was.
PostgreSQL runs each method in one transaction (``run_in_transaction``, ``run_write`` or
``run_startup``). The in-memory storage changes its state only in steps that cannot throw, or puts
it back. A read that fails throws too: an empty result
or ``nullopt`` means that nothing matches, never that the read failed. In SQLite,
``SqliteStatement::step_row()`` makes every read tell ``SQLITE_DONE`` from an error. The one
exception is the check whether a bag is still referenced: it runs after a commit, and a failed
check keeps the bag. The audit log follows the same rule with ``Stmt::step_row()``: a failed read
of the chain head stops the start, a failed read in the rotation counts as a rotation failure, and
``read()``, ``record_count()`` and ``verify()`` throw instead of answering.

Each write reads the faults it announces in its own transaction, before its commit:
``apply_report_batch`` reads each report's fault before and after it, ``clear_fault`` the fault
before the clear, ``check_time_based_confirmation`` each confirmed fault after the change, and
``reclassify_healed_as_cleared`` each ``HEALED`` fault before the change. The core publishes the
events, writes the audit records and starts the captures from those reads, so a committed write
needs no later read, and a read that fails rolls its write back. The writer runs every write and
the announcement after it on one thread, so no write of this fault manager comes between a commit
and its announcement. ``clear_locked`` writes the event and the audit record from its read with
status CLEARED, the only field a clear changes. Each auto-cleared symptom is read in its own
clear's transaction. A storage error in the symptom loop stops it: the clears committed so far get
their records, the root cause gets its event, which lists only those symptoms, and then the request
fails. The startup reclassification writes each audit record from its read, with status CLEARED.

The one exception is a PostgreSQL commit whose reply never came (``pqxx::in_doubt_error``).
libpqxx raises it only when the connection breaks after ``COMMIT`` was sent
(``basic_transaction::do_commit`` in ``src/transaction.cxx``). An error answer to ``COMMIT``, a
cancel or a statement or lock timeout included, means the transaction rolled back: the server
holds those interrupts from before it writes the commit record (``CommitTransaction`` in
``src/backend/access/transam/xact.c``). So ``run_write`` retries only writes that did not commit.
``PgFaultStorage`` reports an in-doubt commit as ``FaultStorage::CommitInDoubtException`` for
``report_fault_event``, ``apply_report_batch`` and ``clear_fault``, with the transaction id
(``txid_current()``) read in the transaction where a caller uses it, and never retries it: the
server may have applied it.

``report_batch`` queues each report of an in-doubt batch in ``queued_writes_`` with what the
transaction read (``ReportBatchInDoubtException::results``): the fault before it and ``is_new``,
with the report's own time, a steady-clock time and the transaction id. The writer answers each
``accepted=false``. The queue holds only writes of unknown outcome. Each ``report_batch``,
``clear`` and ``tick`` decides it first, oldest first, and stops at the first read that fails. All
three run on the writer thread under the core mutex, so the queue is read and changed on that
thread only. While the queue is not empty, a one-second timer of ``FaultManagerNode`` queues a
writer tick; a tick runs no job before it is due. The node starts that timer after it sends
answers and ``has_queued_writes`` (an atomic flag the core sets under its mutex) is true, and the
timer stops itself once the flag is false. The first read that fails while the queue waits is
logged as a warning, each retry at debug level, and one info line when the queue is empty again.

A queued report is stored when the read shows its commit: ``last_occurred_ns`` (FAILED) or
``last_passed_ns`` (PASSED) equal to the report's time, which no other write stores. When it does
not, a later report of the same code in the same batch may hold that field, so the queue asks
``FaultStorage::commit_status`` for the batch's transaction. A stored report whose fault is still
as the report left it is announced as if read at once: no clear since, its own time as above, and
the other times as before the report, except a ``confirmed_at_ns`` the report set itself. A stored
report whose fault changed since gets the audit records the read still proves, the occurrence of a
new fault and a confirmation whose ``confirmed_at_ns`` is the report's time, and nothing is
announced. A report that ``commit_status`` says was not committed is written again, once, through
``apply_report_batch`` on the writer thread, with its own fields, debounce config and arrival
time. It is then announced late from that write's own reads, and gets no second answer. When that
write is in doubt too, the report stays first in the queue with the new transaction id. A report
whose outcome stays unknown, or that has no transaction id, writes and announces nothing, and one
WARN is logged. While a write of a code waits in the queue, ``report_batch`` throws
``StorageUnavailableError`` for a batch with that code, ``clear`` answers it as unavailable, and the
symptom loop of a clear stops at it: the writer retries them, and each retry decides the queue
first. So the writes of one code apply in arrival order. An announced queued report keeps its
commit times. Its event carries the report's time. ``process_fault`` gets the steady-clock time, and drops only the root causes whose
window ended before it; the correlation cleanup keeps every window that was still open at the
oldest queued write. So the mute decision is the one a read at the commit would have made. The
capture and the freeze frame run at the announcement.

``clear_locked`` answers an in-doubt clear ``success=false`` and queues it in ``queued_writes_``,
behind the reports, with the fault as its transaction read it, the transaction id and the time of
the clear. The queue asks ``FaultStorage::commit_status`` for it; ``PgFaultStorage`` answers from
``txid_status()``. Committed: ``announce_clear`` runs as for a direct clear. The event and the
audit record of the cleared fault carry the time of the clear; the correlation auto-clear of its
symptoms runs then, as new writes. Not committed, unknown (``NULL``, or any error but a lost
connection) or no id: nothing is announced, and one line is logged. ``in progress`` is the
session of the lost connection, which a delayed ``COMMIT`` could still reach: ``commit_status``
ends it with ``pg_terminate_backend`` (the node's own role may end its own sessions) and answers
``kInProgress``, and the queue stops there, for a queued report too, until the next pass reads
the final status. A transaction whose commit had started still commits; any other rolls back.
When no session with that transaction can be ended, the status is read again and an ``in
progress`` that remains is unknown. A lost
connection keeps the clear queued, as a failed read keeps a report. ``announce_clear`` queues an
auto-cleared symptom whose clear throws ``CommitInDoubtException`` the same way, with
``skip_correlation_auto_clear`` set, and stops its symptom loop. The root cause's event leaves that
symptom out, and the request fails. A committed symptom clear is announced with an event of its
own, carrying the time of its clear. The time-based confirmation and the startup reclassification
treat an unknown commit outcome as a lost connection: when the server committed it, that change
gets no audit record, event or capture.

``FaultManagerNode`` wraps each read service and each timer callback where it registers it, with
``guarded_service`` and ``guarded_timer``. The service wrapper catches the exception, logs it at
ERROR and answers on a fresh response: ``success=false`` with ``Fault storage unavailable:`` and
the reason, an empty list for ``ListFaults``. ``ReportFault`` and ``ClearFault`` catch an exception
on the executor side the same way (``accepted=false``, ``success=false``). A tick job that throws
on the writer thread is logged by ``FaultManagerCore::tick``; its next run tries again. So a
storage error never leaves an executor callback or the writer thread, and the process keeps
serving. ``AuditFailClosedError``, thrown when ``audit_log.fail_closed`` is set and an audit append
fails, passes the wrappers and the writer and ends the process. The capture pool and the rosbag
store thread catch every exception in their own loops.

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
belongs to its code and can have several sources.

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
occupy disk that nothing can find and nothing can evict.

Known interval: between the empty-buffer flush and the moment the recording guard is
published, the writer is being created - directory creation plus a storage-backend open.
Messages arriving in that interval take the buffering path rather than the new bag, so a
post-fault-only recording can miss its first few milliseconds. They are not lost; they
stay in the ring buffer and serve the next fault as pre-history.
