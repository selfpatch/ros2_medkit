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
               + clear(code, source_id, skip_correlation_auto_clear): ClearOutcome
               + list(query): ListOutcome
               + get(code, source_id): FaultDetail
               + record_transition(...): void
               + tick(wall_now_ns): void
           }

           class EventSink <<interface>> {
               + publish(event): void
           }

           class CaptureHooks <<interface>> {
               + capture_now(id, severity): CaptureResult
               + on_prefailed(id): void
               + on_cleared(id): void
               + on_healed(id): bool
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
   - Uses ``std::map`` keyed by ``FaultId`` (``fault_code``, ``owner``) for O(log n) lookups, ordered by
   code first. A shared record has owner ``*``; the hooks, the capture cooldowns and the rosbag links use
   the same key
   - Protected by ``std::mutex`` for concurrent service request handling
   - Keeps one record per ``FaultId``: one record shared by every source of a code, or one per source for a code configured ``per_source``
   - Implements severity escalation per record (higher severity overwrites lower, across occurrences too)
   - Tracks occurrence counts and all reporting sources per record

4. **FaultState** - Internal representation of one fault record
   - Maps directly to ``ros2_medkit_msgs::msg::Fault`` via ``to_msg()``
   - Carries its owner and uses ``std::set`` for reporting_sources to ensure uniqueness
   - Tracks first and last occurrence timestamps
   - Manages fault status lifecycle with debounce (PREFAILED -> CONFIRMED -> CLEARED)

5. **CaptureThreadPool** - Bounded worker pool for snapshot capture
   Under a fault storm the node enqueues capture jobs into a bounded ``CaptureThreadPool``
   (``pool_size`` workers draining a ``queue_depth``-bounded queue) rather than spawning one
   thread per fault. The bounded queue bounds memory, and the destructor joins the pool before
   rosbag teardown.

   Each job keeps its fault's severity: ``capture_now`` passes the severity of the confirmation, and
   ``CaptureHooks::on_severity_changed`` updates every queued job of a code whose stored severity a
   report changed (``CaptureThreadPool::update_severity``). A job's priority comes from
   ``RosbagRetention::capture_priorities``, which resolves each code with its job's severity from the
   policy snapshot, with no storage call. It runs when a worker picks a job and when a full queue
   chooses its victim: one call per decision with every job it compares, so one decision uses one
   policy snapshot, and a rule changed later applies to the next decision. A worker runs the highest
   priority, FIFO among equals. A full queue drops the lowest, the incoming job included; the
   full-queue policy (``reject_newest``/``drop_oldest``) picks the newest or the oldest among equal
   lowest priorities. ``EnqueueOutcome`` names the dropped code and the priority the decision used;
   the node logs one WARN per drop, not throttled. The reads run outside the queue mutex on a copy of
   the pending jobs. Each job carries a unique sequence number, and a decision applies only when the
   pending jobs and their severities are unchanged after the read; else the read repeats. After
   ``kMaxPriorityReads`` (3) a pick takes the job with the highest priority of the last read among
   the jobs it read that are still pending, the oldest when none is; a drop is FIFO; each logs one
   DEBUG line. ``enqueue`` and ``update_severity`` run in the core's capture hooks, under the core
   mutex; a worker's reads hold no core lock. Without valid rules every priority is 0: FIFO and the
   policy alone.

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

- **Input validation**: fault_code and source_id cannot be empty, source_id cannot be the reserved ``*``, event_type must be valid
- **Event types**: FAILED (fault detected) or PASSED (fault condition cleared)
- **Debounce**: FAILED events decrement counter, PASSED events increment counter
- **Record identity**: ``FaultManagerCore::record_id_for`` decides it. A code configured ``per_source``
  has one record per source_id, any other code one record shared by all its sources (owner ``*``,
  which ``ReportFault`` refuses as a source_id). Each record is debounced, cleared and healed on its own
- **Severity escalation**: A record's severity is updated if a higher one is reported for it
- **Severity mismatch**: A FAILED report whose severity differs from the stored severity of its
  per-source record is logged as a warning, once per code, source and reported severity until the
  record is cleared or the node restarts
- **Request queue**: Holds ``report_fault_queue_depth`` requests (default 100) until the executor
  reads them. The default service QoS holds 10. A reporter has one request in flight per fault code,
  so one reporter can fill the queue alone. Past the depth the middleware drops requests without an
  answer. FaultReporter sends a dropped request again until it is answered. graph_watchdog and the
  gateway's fault triggers report again on their next tick while the condition holds. The OPC UA
  plugin reports once per alarm transition, so for it a dropped report is lost.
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
- **Merge**: The node passes the request's writer GUID as the client key. ``submit_report`` sets
  the job's record with ``FaultManagerCore::record_id_for``, which reads only the configuration. A
  report merges into the client's newest report of the same record when it is identical to it in
  all five fields (``fault_code``, ``event_type``, ``severity``, ``description``, ``source_id``),
  that report is not yet handed to rcl, and no clear of the code arrived after it
  (``cleared_after``). The newest report can be waiting, in flight, or written with its answer not
  yet handed to rcl. Its answer replaces the earlier one, so a job holds one answer and only the
  client's newest request is answered. Any other report is a new event, applied in arrival order: a
  resend that crosses a clear of its code, or follows a different report of the same client and
  record, counts again. Reports of different clients never merge. ``cleared_after`` stays per
  code: a clear names its record only when it runs, so at its arrival it marks the waiting reports
  of every record of its code. ``cleared_after`` is set also for a clear that is not
  applied: during a storage stall, a clear that fails at its deadline still makes the client's
  later resends count as a new event, so the fault can confirm early. No report is lost.
- **No-op PASSED**: The node answers a ``PASSED`` without the writer, after its read of the
  storage, when ``has_job()`` finds no job of its record, the core queues no write of unknown
  commit outcome (``has_queued_writes()``), and the storage holds the record as unknown or
  ``CLEARED``. ``has_job()`` matches a report job by its record and a clear job by its code.
  Such a report does not enter the queue and writes nothing; its read runs on the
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
``run_startup``), on one connection that a ``FifoMutex`` grants in the order the calls ask for it: a
thread that calls in a loop, such as a quota sweep, cannot keep a waiting call out for more than its
current call. The in-memory storage changes its state only in steps that cannot throw, or puts it
back. A read that fails throws too: an empty result
or ``nullopt`` means that nothing matches, never that the read failed. In SQLite,
``SqliteStatement::step_row()`` makes every read tell ``SQLITE_DONE`` from an error. A failed
check whether a bag is still referenced throws too, and the change set rolls back. The audit log follows the same rule with ``Stmt::step_row()``: a failed read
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
(``txid_current()``) read in the transaction where a caller uses it, and as ``RosbagCommitInDoubt``
for ``apply_rosbag_changes`` (below), and never retries it: the server may have applied it.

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

A queued report is stored when the read of its record (``get_fault(id)``) shows its commit: ``last_occurred_ns`` (FAILED) or
``last_passed_ns`` (PASSED) equal to the report's time, which no other write stores. When it does
not, a later report of the same record in the same batch may hold that field, so the queue asks
``FaultStorage::commit_status`` for the batch's transaction. A stored report whose fault is still
as the report left it is announced as if read at once: no clear since, its own time as above, and
the other times as before the report, except a ``confirmed_at_ns`` the report set itself. A stored
report whose fault changed since gets the audit records the read still proves, the occurrence of a
new fault and a confirmation whose ``confirmed_at_ns`` is the report's time, and nothing is
announced. A report that ``commit_status`` says was not committed is written again, once, through
``apply_report_batch`` on the writer thread, with its own fields, debounce config and arrival
time, into the same record. It is then announced late from that write's own reads, and gets no second answer. When that
write is in doubt too, the report stays first in the queue with the new transaction id. A report
whose outcome stays unknown, or that has no transaction id, writes and announces nothing, and one
WARN is logged. While a write of a record waits in the queue (``queued_write_of_locked``),
``report_batch`` throws ``StorageUnavailableError`` for a batch with a report of that record, and the
symptom loop of a clear or a heal stops at a symptom record with such a write. ``clear`` answers as
unavailable while any record of its code has a queued write (``queued_write_of_code_locked``),
before it resolves its record: a clear without a ``source_id`` picks its record from the status of
every record of the code. The writer retries them, and each retry decides the queue first. So the
writes of one record apply in arrival order. An announced queued report keeps its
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
the reason, an empty list for ``ListFaults``, and ``error_code`` ``storage_unavailable`` too for
``DeleteRosbag``. ``ReportFault`` and ``ClearFault`` catch an exception on the executor side the same
way (``accepted=false``, ``success=false``). The timer wrapper logs the exception of an executor
timer; the timer keeps running and its next tick runs the job again. A tick job that throws on the
writer thread is logged by ``FaultManagerCore::tick``; its next run tries again. The set-parameters
callback is wrapped with ``guarded_parameters``, which logs the exception and refuses the set with
``successful=false`` and the reason. So a storage error never leaves an executor callback or the
writer thread, and the process keeps serving. ``AuditFailClosedError``, thrown when
``audit_log.fail_closed`` is set and an audit append fails, passes the wrappers and the writer and
ends the process. ``record_rosbag_deleted_locked`` rethrows the append failure itself, and ``DeleteRosbag``
answers it as a refused delete. The capture pool, the rosbag store thread and the retention worker
catch every exception in their own loops.

Fault Records
~~~~~~~~~~~~~

A fault record is identified by the pair ``(fault_code, owner)``. A code listed with
``per_source: true`` in ``fault_thresholds.config_file`` has one record per reporting source,
owned by the ``source_id`` of its reports. Every other code has one record shared by all its
sources, owned by the reserved id ``*``. Reports are routed to a record by one function,
``record_id_for``, and the storage backends receive the decided identity. This provides:

- **Deduplication**: Prevents fault flooding from repeated reports
- **Source tracking**: A record lists every source that reported it
- **Occurrence counting**: Tracks how many times a record was raised

A per-source record keeps the per-reporter state apart: the debounce counter, the status, the
severity, the occurrence count and the timestamps all belong to one reporter, so one reporter
recovering cannot walk another reporter's fault back from confirmation, and one reporter's CRITICAL
cannot escalate another's record. A shared record has one counter fed by every source.

A request that names a ``source_id`` addresses the record it owns, else the record that source
reports into. Stored records keep the identity they were written with when a code is switched
between the two modes; the node logs a warning per code at startup.

Severity Escalation
~~~~~~~~~~~~~~~~~~~

When a record is re-reported with a higher severity, the stored severity is updated. This
ensures the record reflects the worst-case condition reported for it.
Severity levels are ordered:
``INFO(0) < WARN(1) < ERROR(2) < CRITICAL(3)``.

A record has one severity. The maximum is kept within an occurrence and across occurrences: a
FAILED report on a CLEARED record starts a new occurrence (``first_occurred`` and
``occurrence_count`` move) but does not lower the severity, and SQLite keeps it across restarts.
Different severities from one source for one code mean a misconfigured reporter, and the maximum
is the conservative choice.

- **Reads, subscribers and the audit log** carry the stored severity of the record:
  ``list_faults``, ``get_fault``, the ``FaultEvent`` payload, and through it the gateway's
  ``/faults/stream`` frames and fault trigger payloads. An event therefore carries what a read of
  the record returns right after the report. Every audit row records the stored severity at its
  transition.
- **Near-miss entries** carry the reported severity: the series is per-report history.
- **Mismatch warning**: when a FAILED report carries another severity than the one stored for its
  record, the node logs the code, both severities and the source. A set of
  ``(fault_code, source_id, severity)`` keys limits it to one line per key for the process
  lifetime, so the log volume does not follow the report rate.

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
CRITICAL severity bypasses debounce and confirms immediately. On a shared record the severity of
the report decides. On a per-source record the check reads the stored severity after the report is
applied, so any FAILED report on a record stored as CRITICAL confirms it, from CLEARED and from the
HEALED latch alike, and no report leaves a per-source record CRITICAL in PREFAILED or PREPASSED.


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
history on the monotonic clock and to ``max_buffer_mb`` of RAM. Each message carries a
monotonic receipt stamp for that age and a wall-clock one for the bag, so a wall-clock step
neither empties the buffer nor keeps a message past the window. Pruning is driven by message arrival, not by a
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
and the duration is then reported as zero. A flush takes the origin from the monotonic
receipt stamp of the oldest message it wrote, so a wall-clock step between buffering and
flushing cannot move it.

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
in one transaction: ``insert`` upserts on ``(fault_code, owner, file_path)``, ``remove`` drops links, and
``remove_recordings`` drops every link of a recording id. It applies no per-fault cap and never
unlinks a file. ``RosbagApplyResult::orphaned_paths`` lists each path whose last link the call
removed, once, so the caller decides what happens to the directory. A throw leaves every row as
it was: ``BEGIN IMMEDIATE`` in SQLite, one ``run_in_transaction`` in PostgreSQL, a copy swapped in
under the mutex in memory. One exception: PostgreSQL throws ``RosbagCommitInDoubt`` when libpqxx
does not know the outcome of the commit (``pqxx::in_doubt_error``, for example a connection lost
during ``COMMIT``). The rows may then be either way, and the call is not retried. SQLite and memory
never throw it. A store in doubt returns ``StoreResult::kInDoubt``, and ``RosbagCapture`` keeps the
bag and logs one warning. A failed reference check throws, so no path is reported orphaned and the
directory stays.

A set must not insert and remove the same link, directly or through ``remove_recordings`` of an
inserted row's recording id. The call throws ``std::invalid_argument`` before it changes a row.
With that rule, applying a set twice leaves the same rows and the second call returns no
orphaned paths.

It is the only write of the rosbag rows. The retention below makes every decision on top of it.

Rosbag retention
""""""""""""""""

``core::RosbagRetention`` holds every rosbag retention decision, each under one retention mutex
except the quota sweep and ``capture_priorities``:

- ``store``: drops the rows of codes whose delete generation moved since they joined the
  recording (see below) and of faults the storage holds as cleared with a deleting clear
  (``clear_deletes``) or as healed with a deleting heal (``heal_deletes``), applies the per-fault cap in the same change set as the insert,
  then the quota. One hold covers the check, the cap and the insert, so a clear finds the store
  either before its check or after its insert. One store reads each distinct fault once (``fault_facts``, a cache per
  decision) and uses that read for the clear default, the cap and the rank.
  The cap of a fault code is its rule's ``max_bags`` in ``kConfigured``, resolved with the fault's
  current severity, and ``max_bags_per_fault`` in ``kUnconfigured``. ``0`` means no cap. In
  ``kDegraded`` no cap is applied and a clear drops no row: a cap or a delete taken from the defaults
  could remove history that a rule keeps. With ``keep_first``
  and a cap of 2 or more the first link of the record (the oldest stored link, in the backends' order
  ``created_at_ns`` then insertion, read before the change) is never a cap loser, so an incoming row
  that upserts it does not make another link first. ``keep_first`` with a cap below 2 is ignored, with
  one warning per fault record and store. A fault that cannot be read is not capped in that store and
  keeps its row, with one warning per fault and store, also when the clear default read it first. A
  new row that loses the cap is not inserted, and its directory is removed like any other the cap
  frees. The quota runs after the hold: each eviction is one atomic apply, and a clear may land
  between two. A clear on the core mutex so waits for one store's hold, never for a sweep; on
  PostgreSQL each of its storage calls waits for at most the sweep's current call. With
  PostgreSQL that hold is one fault read and one rosbag read per fault record of the recording, plus
  one apply. Without rules (``RetentionMode::kUnconfigured``) the quota evicts the oldest
  recordings first. With rules (``kConfigured``) the hold decides everything before it applies
  anything: it predicts the total after the insert and the cap (the sum per path of the largest
  row, the storage's own rule), picks the recordings the new one may evict, and applies the insert
  and the cap only when it fits; the evictions it picked run after the hold. Both modes read the
  total again before each eviction, so the space a clear freed meanwhile saves recordings: one
  more total read per eviction, and one that ends the evictions. With rules the hold
  also reads the rows and the faults the decision ranks. A recording that does not fit
  after every allowed eviction follows ``over_quota``: ``keep`` stores it over the limit,
  ``drop`` returns ``kDroppedOverQuota`` with nothing applied and the caller removes the bag.
  The quota is enforced when a new recording is stored: if the per-fault cap removes every new
  row (only when the new recording is older than the stored ones, after a backward clock step),
  nothing is evicted in that store.
  In degrade (``kDegraded``) there is no eviction for the quota: a new recording that does not
  fit is dropped. A path the storage already holds (an upserted link) is never
  dropped.
- ``admits_new_recording``: the open-time check. ``RosbagCapture`` asks it where a new recording
  is about to start, before the ring buffer is flushed. It runs in degrade and for a fault whose
  rule says ``over_quota: drop``. It refuses when the stored bytes, less what the cap frees for the
  fault and what the fault's rank may evict, plus the payload bytes of recordings that are closed
  but not stored yet (kept in memory by ``RosbagCapture``, so no file system walk) and the
  estimated size of the recording (the buffered bytes the flush writes times
  ``1 + duration_after_sec / duration_sec``), exceed the quota. With ``topics: entity`` and a
  resolved scope the buffered term counts only the messages on the entity topics. The pending
  term is an estimate of the payload without container and metadata overhead, and the retention
  counts a pending recording only while no stored row names its path. The store still decides
  with the measured size. A refusal leaves the ring buffer in place. The size is an estimate: a recording that grows past it in its post-roll is
  dropped at the store. What the cap frees is computed with the triggering fault code's ``max_bags``
  and ``keep_first``: the codes that join the recording later are not known when it opens.
- ``recording_priority``: the priority of a stored recording.
- ``recording_priorities``: the priority of each of several recordings. One read of the rosbag rows
  and one read per distinct fault code, however many recordings.
- ``recording_list_facts``: for ``ListRosbags``, the priority and ``deletable`` of each of several
  recordings, from the same reads: one read of the rosbag rows, one read per distinct fault code.
  ``deletable`` is the status rule of ``decide_delete``: every linked fault stored and CLEARED or
  HEALED. It leaves out the scope and the protection. ``ListRosbags`` reads them before its
  stale-row cleanup, so a cleanup that loses the connection does not fail the listing. A failure of
  this read still does.
- ``decide_delete(recording_id, scope_fault_codes)`` and ``delete_recording(rows)``: the two halves
  of ``DeleteRosbag``, see below.
- ``on_fault_cleared``, ``on_fault_healed`` and ``on_startup_reclassified``: one status change of a
  fault, in one hold of the mutex, and the only decision of it. The clear and the heal decide with
  ``deletes_under`` at the severity the write read in its own transaction, which the core passes
  through the hook: the ``on_cleared`` of the rule in ``kConfigured`` when the rule sets it, else
  ``auto_cleanup`` and a ``max_bags`` of 1; the ``on_healed`` of the rule in ``kConfigured``, never
  otherwise. They make no storage call before the removal. The startup reclassification reads the
  fault and deletes only on an explicit ``on_cleared: delete``, where the clear default does not
  apply; a fault it cannot read loses nothing, with one WARN. The private ``clear_deletes`` and
  ``heal_deletes`` serve the store's ``row_still_wanted`` and ``apply_status_action_if_current``. A
  deleting change sets ``RemovalOutcome::deletes``, advances the code's delete generation and removes
  every row of the code, with ``RemovalReason::kCleared`` or ``kHealed``. Without rules
  (``kUnconfigured``) the clear default applies, and the heal and the startup reclassification
  keep. With invalid rules (``kDegraded``) the clear keeps as well. ``RosbagCapture`` calls the first two from the
  clear and heal hooks; the node calls the third for each code ``reclassify_stale_healed`` returns,
  and posts the directories to the retention worker.
- ``delete_generation``: the code's delete generation, read by ``RosbagCapture`` when a code joins a
  recording. It takes only the generation lock, so a confirmation never waits for a store that is
  writing to a slow storage.
- ``forget_recording``: removes the rows of a recording whose directory is gone, for the node's
  startup storage check, ``GetRosbag`` and ``ListRosbags``. The node builds the retention also with
  rosbag capture off, so this cleanup runs then too. When the storage refuses the removal or loses
  the connection, the rows stay; when the commit is in doubt (``RosbagCommitInDoubt``), they may
  stay. The node logs a warning: ``GetRosbag`` still answers that the file is missing, and
  ``ListRosbags`` answers with every recording that is on disk and without the stale ones. After one
  refused or in-doubt removal a listing tries no other, so it waits on a failing storage once. The
  next lookup tries again.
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
- ``evict_one_for_space(scope)``: one removal step of the free-space floor. ``SpaceScope`` holds the
  pass's own recording (``own_recording_id``, ``own_created_at_ns``; empty for the periodic pass),
  ``other_device_paths``, ``unremovable_paths`` and ``missing_paths``. It loads the policy snapshot once; from it come
  the limit and the order. The limit is the priority of the own recording
  (``stored_recording_priority``, from its rows), or none when the id is empty (the periodic pass);
  an own recording no row names any more ends the step with ``kOwnGone``. It reads
  ``get_all_rosbag_files`` once and leaves out a recording in ``other_device_paths`` or
  ``unremovable_paths``, and a recording other than the own one whose ``created_at_ns`` (of its
  first row) is at or after ``own_created_at_ns`` and whose priority is the limit: that one is left
  to its own pass, so the order stays oldest first however the passes and the stores interleave. A
  later recording of a lower priority stays, so the own recording never goes while one is left. It
  ranks the rest whose priority is at most the limit in the eviction order below, picks the first
  one that is not the own recording, or that one when it is the only candidate, and removes every
  link of it in one change set. It returns a ``SpaceStep``: ``kRemoved`` with the directory
  (``RemovalReason::kFreeSpace``), ``kNoCandidate`` when no candidate is left, ``kOwnGone``, or
  ``kFailed``. A read
  or apply failure logs one WARN and returns ``kFailed``; ``RosbagCommitInDoubt`` logs one WARN that
  the outcome is unknown and returns ``kFailed``, so the directory stays. It never reads the free
  space: that is a file system call.
- ``has_space_candidate_for_fault(fault_code, other_device_paths, unremovable_paths,
  missing_paths)``: the same choice without the removal, for the open-time floor check, with the
  priority of the fault's rule (0 unless ``kConfigured``) as the limit, both from one policy
  snapshot, and without a recording in ``other_device_paths`` or ``unremovable_paths``. A recording
  in ``missing_paths`` does not count: dropping its rows frees nothing. A failed read answers true
  and logs one WARN.
- ``capture_priorities(fault_codes, severities)``: the priorities of captures in the capture queue,
  without the retention mutex, so a capture pick does not wait behind a store, a floor pass or a
  sweep that holds it during its storage calls. It loads the policy snapshot once with
  ``std::atomic_load`` and resolves each code's rule with the severity its queued job holds. It reads
  no storage, so a full-queue drop under the core mutex costs no round trip at any queue depth. 0
  unless ``kConfigured``. It logs nothing and never throws.

**Delete generation.** A recording closes on the executor and is stored later on the store worker,
so a fault can heal or be cleared, and fail again, between the two. The status at the store then
says nothing about the delete action in between. ``RosbagRetention`` keeps, under a lock of its own, a
counter per fault record that each deleting clear, heal and startup reclassification advances. A code
reads it when it joins a recording: ``RosbagCapture::on_fault_confirmed`` reads it before the
attach and before the open, so the primary and every attached code carry the value they read. A
code already in the recording that confirms again inside the window carries the value of that
confirmation: the detach can miss a delete action (a removal that throws, a heal before the
post-roll is published), and the older value would drop the new episode's row. The
values travel with the recording (``ClosedRecording::delete_generations``, and the inline store
path), and ``store`` drops the row of a code whose counter moved since; a recording that keeps no
row is discarded (``kAllFaultsCleared``). The map holds one entry per record that ever had a delete
action and is looked up only by record. A code that joins after the delete action keeps its row,
unless the store finds its fault still HEALED or CLEARED with delete: the capture of a confirmation
runs on the capture pool, so it can join after a heal that came later than the confirmation.

``RosbagCapture::on_fault_cleared`` and ``on_fault_healed`` run in the core's hooks, under the core
mutex. Each calls the retention's operation once; it is the only decision of the change. Only when
the outcome says ``deletes`` it takes ``post_fault_timer_mutex_`` to detach the code from an
in-flight recording, releases it, and posts the directories to the retention worker. ``!enabled`` returns
early; ``auto_cleanup`` is only the clear default. ``on_fault_healed`` returns ``deletes`` through
``CaptureHooks::on_healed``, also when the removal throws; the core then erases the code's recapture
cooldown, as ``clear_locked`` does, so the next episode of the fault is captured. A heal whose
PostgreSQL commit outcome is unknown reaches ``on_healed`` from ``announce_queued_writes_locked``
once the storage says it was stored, with the severity of that read, only while
``still_as_committed`` holds for its PASSED. A removal that fails, also on a connection lost right
after the commit, is not retried.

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
``RosbagRetention::cap_under`` under both states, with the fault's severity (no cap in ``kDegraded``, as
the store), and passes every code whose
cap went down to ``RosbagRetention::trim_to_caps`` (the store's cap path, ``cap_changes``, with the codes
and no new row, in one change set; reason ``kCap``). For each stored fault in CLEARED or HEALED whose
``deletes_under`` went from keep to delete (keep in ``kDegraded``) it calls ``core.run_status_action`` with
``RosbagRetention::apply_status_action_if_current``, which re-reads the fault under the core mutex and acts
as the status change, the delete generation advanced, only while the fault is still in that status. An
action that deleted the recordings ends the recapture cooldown of the code, as a deleting heal does. The
lock order is core -> retention -> storage, as for a clear from the service. Only when the periodic job
starts, or ``RetentionPolicy::same_passes`` finds a changed max age, floor or interval, it sets the
periodic job with the new interval and runs one sweep and one floor pass (``run_retention_passes``); when
the periodic job stops, it clears it. ``periodic_interval_sec_`` holds the interval set on the worker:
a job with no previous state compares the interval with it. A failing pass logs its own
WARN; a failed part (caps, status actions, sweep, floor) then makes the job log one summary WARN naming
the parts not applied and set ``applied_retention_`` to null. A null ``applied_retention_`` means no
state applied in full: the next job counts no cap and no ``delete`` action as applied, so it trims every
code to its cap, applies every delete action and runs the passes. A job with no failure logs
``Rosbag retention change applied`` and sets ``applied_retention_`` to its state, or to null when
``RosbagRetention::holds_protection`` was true as it started: protected rows were skipped. When the
protection ends (``storage_found_again``, or ``retry_rosbag_storage_check`` once the storage answers),
``post_retention_reapply`` posts one job that applies the configured rules when ``applied_retention_``
is null.

The capture queue (``capture_priorities``), the open-time checks (``admits_new_recording``,
``RosbagCapture::floor_admits_recording``), the floor pass (``RosbagCapture::floor_bytes()``, read once
per pass) and the periodic job (``run_retention_passes``) read the snapshot ``set_policy`` publishes, so a
change reaches them without a copy to refresh.

An invalid retention configuration degrades the node: the policy stays unset and the node reports
``ROSBAG_RETENTION_CONFIG_INVALID`` through the writer. The core calls
``CaptureHooks::on_confirmed`` when a fault moved to CONFIRMED (a report, or the tick), not gated by muting
or the capture cooldown: the node records the request and arms a wall timer, which re-reports. When the
commit outcome of a FAILED report of a fault that was not CONFIRMED is unknown (PostgreSQL), the core calls
``on_confirm_candidate`` instead and the timer reads that fault's status first. A successful clear of the own
fault, or of a root cause that auto-clears it, drops both and records the clear's steady-clock time: the core
calls ``CaptureHooks::on_clear_committed`` with the time read right after the commit, for a direct clear in
``clear_locked`` and for a clear of unknown commit outcome when the queue announces it. ``on_confirmed``
carries the steady-clock time of the commit that confirmed the fault, also when the core announces it later;
a confirmation committed at or before the last clear does not set the flag.

These three hooks run on the writer thread under the core mutex, so they only append to an inbox
(``post_to_inbox``) under ``inbox_mutex_``, a leaf lock taken after the core mutex, and reset the answer
timer. The executor runs the entries in the order the core posted them (``drain_inbox``) with the
handlers ``on_confirmed``, ``on_confirm_candidate``, ``retention_config_fault_cleared`` and
``storage_fault_cleared``: ``send_answers`` after it takes the answers, and each timer pass first. Every
own-fault member, ``retention_degraded_`` included, is read and written on the executor only. Only the order
against a clear entry matters, so after the last clear entry one confirmation entry with the latest time and
one entry per candidate code decide the same: later ones merge into them. A confirmation of the own code and a
clear that covers neither own fault post nothing. A timer pass that finds writes of unknown commit outcome in
the core (``has_queued_writes``) queues a writer tick and retries; once the flag reads false, the entries of
the decision that emptied the queue are in the inbox, so a queued clear drops the flag and the candidates
before the pass reads them. The timer is created cancelled and runs on the
executor thread only while something is pending: the flag, or the startup report or clear not answered
as done yet. A pass that a storage error stops logs a warning and leaves the timer armed: what was
pending stays pending, and the next pass tries again.

The report and the clear of the own faults go through the writer, as a ``ReportFault`` and a
``ClearFault`` call do: ``submit_own_report`` and ``submit_own_clear`` (which reads the fault first and
queues nothing for a fault not stored or CLEARED). The pass is two-phase. Each own action keeps its
pending state (``retention_startup_pending_``, ``retention_reraise_``, ``storage_fault_action_``) and a
request counter; each own fault code has one ``OwnFaultWrites::in_flight`` flag, so the writer holds
at most one write per own code and no own report merges into another. A pass queues what is pending
and not in flight. The answer runs on the executor (``send_answers``), clears the flag, and ends the
action on accepted, success or not found, unless a newer request of the action came since. An own write
that is accepted or applied makes ``send_answers`` run one pass after the answers it took while the
timer is armed, so the timer stops as soon as nothing is pending. A full
queue or a stopping writer never answers: the flag is cleared at once and the next pass retries. The
constructor's first pass, the timer and ``storage_found_again`` all use these steps. A report of an
own fault that the pass queues while an operator's clear of that fault waits in the writer or is
being written is written after the clear: the fault is CONFIRMED again. Both own faults record nothing.

**Startup storage check.** ``FaultManagerNode::check_rosbag_storage_at_startup()`` runs once in the
constructor, after the retention and the worker and before the startup reclassification and the
services, also with rosbag capture off, so its result is known before any rule removes a row. It first
sets ``rosbag_storage_path_`` from ``snapshots.rosbag.storage_path``; with capture off that parameter
is not declared, so it reads the override, and ``warn_on_unused_overrides`` does not list it. It reads
``get_all_rosbag_files`` and ``FaultStorage::get_rosbag_store_id`` once, keeps one directory per
recording id and checks each with ``std::filesystem::exists`` outside the retention mutex; an error of
that call counts as neither found nor missing (``look_up_directory``), so it is not forgotten and is
protected when the storage is unavailable. ``GetRosbag`` and ``ListRosbags`` treat a failed lookup the
same way: not served, not removed, no recovery. ``ListRosbags`` names each stored recording it leaves
out, after a failed lookup or for a missing directory kept while the storage is unavailable, once in
``unavailable_recording_ids``. The gateway's ``find_recording`` reads an id named there as
unavailable, never as absent, and the bulk-data listing answers each of them as a ``DataError`` in
``x-medkit.errors``.

The store marker is the empty file ``.ros2_medkit_rosbag_store.<id>`` in the storage path, looked up
by its name; the id is saved in the one-row table ``rosbag_store`` (``get_rosbag_store_id``,
``set_rosbag_store_id``; SQLite, PostgreSQL and the in-memory storage). Empty, it takes no bytes from
the free space the floor measures. The storage is available with an empty ``rosbag_storage_path_``
(the system temp directory, which a reboot usually empties; no marker there), with no rows, with a
saved id when its marker exists, and with no saved id when a recorded directory exists. It is also
available when a recorded directory is found and no row names a directory in the storage path
(``path_moved``): the path was changed with the old recordings kept, which are served where they
are, and one INFO says so. A row in the path whose directory is not found keeps the marker rule. The
marker is written at the start only for a directory found in the path. With no saved
id, rows and no recorded directory, the check saves a new id with ``set_rosbag_store_id`` before it
decides, writes no marker, and goes on as for a saved id whose marker is missing; the ERROR names the
marker with a ``touch`` command, and ``unavailable_store_id_new_`` is set. The filesystem of the path
proves nothing: in a container every bind mount has another ``st_dev`` than ``/``, also over a bare
host mount point. A save that throws logs one WARN and keeps the rule of a found directory for this
start. The check logs
``rosbag storage check: rows=<n> recordings=<n> missing=<n> available=<true|false>
marker=<unchecked|match|missing|other|unreadable>`` at DEBUG; ``other`` lists the directory for the
markers of other stores. Available: each missing recording goes through ``forget_recording``, its
directories are posted to the retention worker, a ``ROSBAG_STORAGE_UNAVAILABLE`` of an earlier start
is cleared, and without a matching marker ``write_store_marker`` creates the marker, removes the
markers of other stores and then saves the id, a new one when none is saved. It runs at once when the
check found a recorded directory and the storage path is a directory. Otherwise, with capture on, the
node sets ``store_marker_pending_`` and a hook with ``RosbagRetention::set_store_hook``, and the first
``store`` writes the marker on its capture thread, next to that recording: a path with no recorded
directory can be the bare mount point of a disk mounted later. A marker or id that cannot be written
logs one WARN. Unavailable:
``storage_unavailable_`` is set, ``unavailable_store_id_`` takes the saved id, ``unavailable_recordings_``
takes every recording id not found and the node passes them to
``RosbagRetention::protect_recordings``, nothing is removed, one ERROR names the storage path, the
reason and the row count, and the fault is reported. The check itself is ``run_rosbag_storage_check``;
the startup sets the path and the store hook first. A failed read logs one WARN, sets
``storage_check_pending_`` and calls ``RosbagRetention::protect_all_recordings``, so no removal
decision removes a row and ``GetRosbag`` and ``ListRosbags`` keep the rows of missing directories.
The store hook, installed with capture on before capture starts, adds the recording id of each
store to ``stored_before_check_`` until ``storage_check_finished`` runs, and the check drops their
rows after it reads them: a recording stored while the check is pending never counts as finding the
store. The hook records an id before its rows are written, so a row the check reads is never missed.
``retry_rosbag_storage_check`` runs the check again in the own-fault pass, before its storage fault
step, and at the start of ``GetRosbag`` and ``ListRosbags``; a retry that fails logs at DEBUG. The
check that runs ends the protection of every recording (``release_recordings`` when available,
``protect_recordings`` when not) and arms the own-fault timer. With capture off, the parameter block
throws ``InvalidParameterTypeException`` for a ``storage_path`` override that is set and is not a
string, as ``declare_parameter`` does with capture on. The
report or clear runs in the first own-fault pass of the constructor; one not answered as done stays
pending for the own-fault timer, and a successful clear of the fault drops a pending report not yet in
the writer (``storage_fault_cleared``, from the inbox entry of ``CaptureHooks::on_clear_committed``, also
for a clear of unknown commit outcome that the queue announces); the pass decides the queue before its storage
fault step.

The unavailable state lives on the executor thread. While ``storage_unavailable_`` is set,
``GetRosbag`` and ``ListRosbags`` do not call ``forget_recording`` for a missing directory. Each
reads it once per call, then calls ``recheck_store_marker``; the call that finds the storage again
leaves the missing rows to ``storage_found_again``. With a saved id, ``recheck_store_marker`` looks up the marker and
ends the state when it exists. With no saved id, or an id this start saved
(``unavailable_store_id_new_``), each handler calls ``recorded_directory_found(recording_id)`` for
each existing directory, and only an id in ``unavailable_recordings_`` ends it. That call first
creates the marker of that id, or of a new id it saves, so a clear the storage refuses does not
lose it; a marker not written is retried by the own-fault timer (``marker_retry_``). Ending it
(``storage_found_again``) sets ``release_pending_`` and calls ``forget_missing_and_release``: it
reads every rosbag row and looks up each recording's directory once, outside the retention mutex,
then ``RosbagRetention::forget_and_release`` removes the rows of every missing recording,
protected or not, and drops the protection in one hold of the retention mutex. No store sees the
protection gone while those rows still count. That also removes the rows of the recordings
written onto the bare mount point, which the mount hides; their rows would otherwise count toward
the quota of the disk that came back. A read or a removal that throws logs one WARN, keeps the
protection and ``release_pending_``, and each ``GetRosbag``, ``ListRosbags`` and own-fault pass
tries again. Then it arms the own-fault timer and queues the clear of the fault at once; a clear not
answered as done stays pending for the timer. A recording stored
while the storage is unavailable never ends that state, also not at the next start: the marker is
never written while it lasts, and a store from before the marker has a saved id from that start on.

**Protected recordings.** ``protect_recordings`` and ``release_recordings`` set and drop, under the
retention mutex, the recording ids no removal decision of ``RosbagRetention`` removes;
``protect_all_recordings`` protects every recording until either of them runs: the age sweep,
``evict_one_for_space`` and ``has_space_candidate_for_fault`` (through ``space_candidates``), the quota eviction
(``decide_quota`` and ``evict``), the cap (``cap_changes`` neither counts nor removes them, and takes ``keep_first``'s first recording from
the rows it counts; ``decide_quota`` and ``space_candidates`` take it for the eviction order from
``first_paths``, which skips them too), the status
actions (heal, clear, startup reclassification; the delete generation still
advances) and ``forget_recording``. ``decide_delete`` refuses a protected recording with
``kStorageUnavailable``: its directory is on a disk that is not mounted and would stay with no row.
A decision skips their rows and, while a set is held, logs
``<decision>: skipped <n> protected rosbag row(s)`` once at DEBUG. Every quota decision leaves out the
recordings ``protect_recordings`` holds (``outside_quota``, ``quota_bytes``, ``quota_total``):
``admits_new_recording``, the prediction of ``decide_quota`` that the degraded mode and
``over_quota: drop`` act on, and ``evict`` with the check after it in the oldest-first store. They are
not on the filesystem new recordings are written to. ``evict`` runs after the hold on a copy of the
protection read under it (``protection``); the ranked evictions were picked under the hold. The
protection only shrinks once the startup check set it, so neither evicts a recording protected
meanwhile. ``release_recordings`` empties the set, so the
next store counts every recording. ``protect_all_recordings`` keeps their sizes in the quota: when the
oldest-first store stays over it with such bytes, its WARN names them instead of saying the new
recording alone exceeds it.

**A client delete.** ``FaultManagerNode::handle_delete_rosbag`` (``~/delete_rosbag``,
``DeleteRosbag.srv``) opens ``SingleAttemptWrites`` and calls ``FaultManagerCore::delete_rosbag``,
which runs three steps under one hold of the core mutex:

1. ``decide_delete`` under the retention mutex reads the recording's rows and each linked fault once:
   ``kNotFound`` when no row has the id or none of ``scope_fault_codes`` is still linked (a clear or
   a sweep may have removed the only link the gateway's scope rests on), ``kStorageUnavailable`` when
   a read fails, a linked fault is not stored (no path deletes a fault record, so only a failed read
   gets there) or the recording is protected, ``kFaultActive`` with those codes when a linked
   fault is neither CLEARED nor HEALED, else ``kDelete`` with the rows and the linked codes. A
   ``kDelete`` is refused with ``storage_unavailable`` while a linked record has a write of unknown commit
   outcome in the core (``queued_write_of_locked``: the server may still apply it) or the writer holds
   a report into it or a clear of its code (``ReportWriter::has_job``, passed in as a predicate; lock order
   core, then writer, which the writer never takes the other way: it releases its mutex before each core call).
2. ``FaultManagerCore::record_rosbag_deleted_locked`` reads each linked fault and
   appends one ``rosbag_deleted`` event per record with ``FaultAuditLog::append_all``, in one
   transaction. The event is written before the rows go: it records the decision. A failed fault
   read, or with ``audit_log.fail_closed`` a failed append, answers ``storage_unavailable`` and
   nothing is deleted. Without ``fail_closed`` a failed append is logged and counted as a dropped
   write, and the delete goes on.
3. ``delete_recording`` under the retention mutex removes, in one change set, the decided rows still
   stored (``kNotFound`` when none is left). After the core call the node posts the freed directory to the retention
   worker with ``RemovalReason::kClientDelete``, logged ``Recording removed: <recording_id>
   (DELETE)``. ``RosbagCommitInDoubt`` answers ``storage_unavailable`` and posts nothing, so the
   directory stays, as on every other removal path.

The audit cannot run inside a hold of the retention mutex: the lock order is core mutex, retention
mutex, storage. No linked fault changes status between steps 1 and 3, because every status change
takes the core mutex: reports, clears and ticks on the writer thread, and status actions through
``run_status_action``, which refuses (``StorageUnavailableError``) while the record has a write of
unknown commit outcome. The retention worker may remove rows meanwhile, which step 3 handles. Fault
writes wait for the hold: one rows read and one fault read per linked record, the audit append (the
audit log's 5000 ms busy timeout, plus one fault read per record), and one row transaction, each one
attempt (PostgreSQL: 200 ms per lock and 2 s per statement). The callback does not wait for the
directory: the removal runs on the worker after the answer. ``ListRosbags`` fills ``deletable`` per row from ``recording_list_facts``.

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
is taken but the generation lock, a leaf that ``delete_generation`` takes alone, and no file system
call runs. The store worker calls the retention with no lock of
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
- Free-space floor (the retention worker): ``RosbagCapture::run_floor_pass(new_recording_id,
  new_created_at_ns)``. ``measure_free_space`` reads ``std::filesystem::space(path)`` of the nearest
  existing directory of the effective storage path (``storage_path``, or the system temp directory),
  never under the retention mutex: ``available`` decides the floor, ``free`` (the free blocks with the
  root reserve) measures the progress of a removal. Below the floor it first lists, once per pass and
  outside the retention mutex, with one ``get_all_rosbag_files`` read (``list_unreclaimable``): in
  ``missing_paths`` the stored recordings whose directory does not exist (``lstat`` fails with
  ``ENOENT`` or ``ENOTDIR``), in ``unremovable_paths`` those whose ``lstat`` fails with another error
  (``EACCES`` on a parent that cannot be searched, ``ELOOP``, ``EIO``: the directory may exist, and
  dropping its rows would leave its files), in ``other_device_paths`` the others whose directory
  (``lstat``) has another ``st_dev`` than that directory (``stat``), and in ``unremovable_paths`` the
  others whose directory or parent directory fails ``access(W_OK | X_OK)``, which is what
  ``remove_all`` needs to empty a directory and unlink it. Deleting one in ``other_device_paths``
  frees nothing the floor measures, for example the recordings of an earlier ``storage_path`` on
  another disk while the database is kept; deleting one in ``unremovable_paths`` would drop its rows
  and leave its directory. A failed storage read logs one WARN and ends the pass. A recording stored
  during the pass is written under the storage path, so the lists hold for the whole pass. While the
  free space is below the floor it calls ``evict_one_for_space`` with them, removes the returned
  directory on this thread and measures again; it stops when the floor is met or no step is left. A
  step that returned a recording in ``missing_paths`` is not measured: its directory does not exist,
  so the pass takes the next step. The size a row lists is never used for the floor. It returns
  false when a storage read or a step failed or the free space could not be read; a failed removal
  and a measurement that did not rise end the pass with true.
  When the step returns the new recording, the pass removes its directory and logs the drop line
  with ``min_free_disk_mb`` instead of a removal line. ``kFailed`` ends the pass with the step's WARN
  and no second read; ``kNoCandidate`` ends it below the floor with one WARN that names the floor and
  the free space. ``kOwnGone`` ends it with one DEBUG line: a clear removed the rows of the new
  recording, so nothing is left to make room for. A removal that fails (``RetentionWorker::remove_recording`` false, or an error on
  the new recording) ends the pass with its WARN and no second read: the step already removed the
  rows, so the directory stays with no row, and the next pass carries on. The permission check does
  not see ``EBUSY`` or an unwritable subdirectory, so such a recording still loses its rows, at most
  one per pass. A measurement after a removal whose ``free`` is not above the one before it ends
  the pass with one INFO line: a filesystem that frees space late (btrfs, ZFS) or a file held open
  shows nothing yet, and continuing would delete every candidate. ``available`` would stay 0 after
  a removal below the root reserve, so it does not measure progress. Every
  pass ends with ``floor pass: removed=<n> free=<bytes> floor=<bytes> met=<true|false>
  source=<filesystem|test-capacity>`` at DEBUG; ``removed`` counts the steps, a recording in
  ``missing_paths`` included. A failed measurement logs one WARN and ends the pass
  (``free=unknown``). For tests, ``ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE``, read with
  ``std::getenv`` when the node's capture is built, replaces the measurement: the decimal capacity in
  that file, read at each measurement, less the regular files under the storage path
  (``recursive_directory_iterator``, symlinks not followed), at least 0 as ``available`` and not
  floored as ``free``. The value moves with each
  removal, as on a disk that holds only the recordings, so a test sets the floor to be met after an
  exact number of removals while other writers share the disk. Standard C++ only, so the switch works
  on every POSIX target; the capture logs one WARN at startup, and ``source=test-capacity`` marks
  each pass. Two callers post or run it,
  both on the retention worker thread, so one pass runs at a time: after a store that inserted at least
  one row of its recording (``StoreOutcome::new_rows_stored``; a cap that removed every new row keeps
  nothing), the store's thread posts ``run_floor_pass(recording_id, created_at_ns)`` with the
  ``created_at_ns`` of its rows, and each step reads the recording's priority with the rules it ranks
  with, so a rules change while the job waits cannot pair an old limit with new priorities; the
  periodic job runs ``run_floor_pass("", 0)`` after the age sweep. A pass that waits behind another
  job can run after a later recording was stored: it leaves that recording to the later recording's
  own pass when it has the pass's priority; one of a lower priority is a candidate of this pass. The
  floor comes from the policy snapshot of the retention, read again after each measurement, so a
  runtime change applies at the next step of a running pass. A ``RosbagCapture`` built with its own
  retention has no policy and no floor, and in degrade there is no policy.
- Open-time floor check (the capture pool, under the node's rosbag mutex): when a recording is about
  to open, after the quota check, ``RosbagCapture::floor_admits_recording`` measures the free space.
  Below the floor it asks ``list_unreclaimable`` and ``has_space_candidate_for_fault``; with no
  candidate the recording does not start and one INFO line names the floor. A failed read lets it
  start, with one WARN. A fault that joins an open burst is not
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
