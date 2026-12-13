Fault Manager Configuration
===========================

The ``ros2_medkit_fault_manager`` node aggregates and manages faults from multiple sources.
This page documents all configuration parameters.

.. contents:: Table of Contents
   :local:
   :depth: 2

Basic Configuration
-------------------

A configuration the node cannot start with stops it at startup: it logs ``Fault manager did not
start`` with the reason and exits with code 1. SIGINT or SIGTERM during startup is held until the
node has started; the node then stops and exits with code 0.

Storage
~~~~~~~

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       storage_type: "sqlite"              # Storage backend: "sqlite", "memory" or "postgres"
       database_path: "/var/lib/ros2_medkit/faults.db"  # Path for sqlite storage
       database_url: ""                    # PostgreSQL connection string; empty = libpq environment variables

.. list-table::
   :header-rows: 1
   :widths: 25 15 60

   * - Parameter
     - Default
     - Description
   * - ``storage_type``
     - ``sqlite``
     - Storage backend. ``sqlite`` persists faults to disk, ``memory`` keeps in RAM only, ``postgres``
       stores them in a PostgreSQL server (see `PostgreSQL Storage`_).
   * - ``database_path``
     - ``/var/lib/ros2_medkit/faults.db``
     - File path for SQLite database. Directory must exist and be writable.
   * - ``database_url``
     - ``""``
     - PostgreSQL connection string, as a URI (``postgresql://db-host:5432/faults``) or as
       ``key=value`` pairs. Empty takes the connection from the libpq environment variables
       (``PGHOST``, ``PGPORT``, ``PGDATABASE``, ``PGUSER``, ``PGPASSWORD``) and ``~/.pgpass``.
       Keep the password out of this parameter: any process on the ROS graph can read parameters.

Storage Errors
~~~~~~~~~~~~~~

A request that the storage refuses fails alone, and the node keeps running. Examples: a read
fails, or PostgreSQL rejects a statement. Every write is one transaction, and it reads the faults it
announces in that same transaction: a refused write changes nothing, and the event, audit records and
capture of a committed write need no later read. The one exception is a PostgreSQL commit whose
outcome is unknown, described below for ``ReportFault`` and ``ClearFault``. A storage that cannot
write now delays ``ReportFault`` and ``ClearFault`` instead, see
`Reports While the Storage Cannot Write`_.

- A service that has an error field answers ``success=false`` and ``Fault storage unavailable:``
  with the reason. A read that fails is answered this way too, never as "not found" or as an
  empty result. ``ReportFault`` answers ``accepted=false`` only for a validation error, a report
  that the storage refuses for its content, or a commit whose outcome is unknown. The fault
  reporter does not send a report again after any answer.
- With PostgreSQL, a connection lost while the commit of a batch of reports is pending leaves the
  outcome unknown: the server may have applied the batch or not. The node never sends that commit
  again. ``ReportFault`` answers ``accepted=false`` for each report of the batch, and a later read
  decides, in the same run: at the next report or clear, at the next tick of the time-based
  confirmation or correlation cleanup timer, or from a timer that queues such a tick once a second
  while such writes wait. All of it runs on the writer thread. When the fault holds the report's
  time (``last_occurred`` for a FAILED report, ``last_passed`` for a PASSED one), the report was
  stored. When it does not, the node asks the server whether the batch's transaction committed: a
  later report of the same code in the same batch hides the earlier one's time. A stored report
  gets its event, audit records and capture only while the fault is as that report left it. When a
  later write changed the fault first, only the audit records that the read still proves are
  written, the occurrence and the confirmation, and nothing is announced. A report that the server
  did not commit is written again by the node, once, with its own fields and arrival time, and
  then announced like a stored one; it gets no second answer. When that write is in doubt too, it
  waits again for its new transaction. While the server says the transaction still runs, the node
  ends that session (``pg_terminate_backend``): a delayed ``COMMIT`` can then no longer apply it,
  and the transaction rolls back unless its commit had already started. The node logs
  ``ReportFault of '<code>' still runs on the server; it is asked about again`` and asks at the
  next pass, when the server answers for good. A report whose outcome the server cannot tell is
  lost: the node logs ``ReportFault of '<code>' may be lost`` as a warning. Until a queued write is decided,
  the later reports and clears of its code wait, as in an outage, so the events of one code are
  applied in arrival order; a ``PASSED`` goes through the writer while any write is queued. The
  first failed read is logged as a warning, each retry at debug level, and the node logs
  ``The write queue is empty again`` once every queued write is decided. A restart in between
  loses them.
- A report announced this way keeps the time of its commit. Its event carries that time, and
  correlation decides as of that time: a symptom committed inside its root cause's window is
  muted and cleared with the root cause, however late it is read. The capture runs at the read,
  one second or more after the commit. So the freeze frame holds the values of that moment, and
  the rosbag recording still holds the confirmation only while the delay is shorter than
  ``snapshots.rosbag.duration_sec``.
- PostgreSQL rolls back a transaction whose ``COMMIT`` it answers with an error, a cancel or a
  timeout included: the outcome is unknown only when the connection breaks after ``COMMIT`` was
  sent and before its answer arrived.
- ``ListFaults`` has no error field and answers with an empty list, so its client cannot tell a
  refused request from an empty store.
- ``ClearFault`` reads the fault in the clear's own transaction, so a failed read clears nothing. When a
  correlated symptom cannot be cleared, the root cause stays cleared, with its event and audit
  record, and ``ClearFault`` answers ``success=false`` with the error. The event and
  ``auto_cleared_codes`` list the symptoms that were cleared before the error.
- With PostgreSQL, a connection lost while a clear's commit is pending leaves the outcome
  unknown. ``ClearFault`` answers ``success=false``, and the clear waits in the same queue as the
  reports above, in commit order. Once the server answers again, the node asks it whether the
  clear's transaction committed. Committed: the clear is announced as a direct clear would be,
  with its event, audit record and the auto-clear of its correlated symptoms. The event and the
  audit record of the cleared fault carry the time of the clear; the symptoms are cleared at that
  moment, also when they changed in between. Not committed: nothing is announced, and the node
  logs ``ClearFault of '<code>' is not announced: it was not committed``. While the server says
  the transaction still runs, the node ends that session and asks again, as for a report. When
  the server cannot tell, nothing is announced either, and the node logs a warning. A restart of the node in
  between loses the queued clear.
- The same holds for a correlated symptom whose clear commit has an unknown outcome while
  ``ClearFault`` clears its root cause. The root cause stays cleared, with its event and audit
  record, and ``ClearFault`` answers ``success=false`` with the error, as for any symptom that
  cannot be cleared. The root cause's event does not list that symptom. When the server says the
  symptom's clear committed, the symptom gets a ``CLEARED`` event of its own and its audit record,
  both with the time of its clear. Otherwise nothing is announced for it, and the node logs one
  line, with the symptom's code.
- The time-based confirmation timer reads each fault it confirms in the confirming transaction. A
  pass that fails, its read included, confirms nothing: the faults stay ``PREFAILED``, and the next
  pass, one second later, tries again. A committed confirmation gets its audit record, with status
  ``CONFIRMED`` and the time it was stored, its event and its capture in the same pass. The timer
  logs a failure and keeps running.
- The node logs each failure with its reason.
- At startup the node stops with exit code 1 when it cannot open its storage: the SQLite file or
  its schema cannot be created, ``database_url`` is not a valid connection string, the PostgreSQL
  server refuses the schema, or the audit log cannot be opened or its chain head cannot be read. A
  PostgreSQL server that cannot be reached does not stop it: the node starts without storage, see
  `PostgreSQL Storage`_.
- With ``audit_log.fail_closed`` set, a failed audit append still ends the process.

Reports While the Storage Cannot Write
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

One writer thread runs every write of the fault state in the order the requests arrive: reports,
``ClearFault`` and the timer passes. Reads (``ListFaults``, ``GetFault``, snapshots, rosbags) share
the storage connection with it, so a read waits at most for the one write attempt in progress,
never for the writer's retry backoff, and reads answer while a write waits. On PostgreSQL every
transaction after startup, reads included, waits at most 200 ms for each lock held by another
session and 2 s for each statement; a read past that bound answers its error at once. The waits
without a bound are listed in `PostgreSQL Storage`_. ``GetRosbag`` and ``ListRosbags`` delete the
rows of a bag file that is gone with one attempt; when the storage cannot write, the rows stay for
a later read.

- ``ReportFault`` answers ``accepted=true`` only after the report is committed, except a ``PASSED``
  that changes nothing (see below), which is accepted with no write. SQLite syncs every commit to
  disk (``synchronous=FULL``), so an answered report survives a crash of the node.
- The reports that arrive while a write runs are written together, in one transaction, as soon as
  it ends.
- A request is a resend, and merges into the client's newest request of the same fault code, when
  it is identical to that request in all five fields (``fault_code``, ``event_type``,
  ``severity``, ``description``, ``source_id``), that request's answer is not sent yet, and no
  ``ClearFault`` of the code arrived after it. The earlier request can be waiting, being written,
  or written with its answer not yet sent. Only the newest request of the client is answered.
  Requests of different clients never merge. Any other request is a new event: a resend that
  crosses a ``ClearFault`` of its code, or follows a different report of the same client and code,
  counts again. A ``ClearFault`` that is not applied ends the merge too: during a storage stall, a
  clear that fails at its deadline still makes the client's later resends of that code count as a
  new event, so the fault can confirm early. A ``ClearFault`` whose PostgreSQL commit has an
  unknown outcome ends it the same way. No report is lost.
- A ``PASSED`` for a code that the storage does not hold or holds as ``CLEARED`` writes nothing.
  When no request of that code waits in the writer, and no PostgreSQL write of unknown commit
  outcome waits to be decided, it does not enter the queue: it answers
  ``accepted=true`` after its read of the storage, also while other reports wait for the storage.
  That read waits at most for the commit in progress.
- A report's event time (``first_occurred``, ``last_occurred``) is the time it arrived, also when
  it waits for the storage.
- A storage that cannot write now delays the reports; it does not refuse them. Examples: another
  process holds the SQLite write lock, the disk is full, an I/O error, or the PostgreSQL connection
  is lost before ``COMMIT``. The reports stay unanswered and are written when the storage
  takes writes again. The node tries again after 50 ms, doubling up to 1 s. It logs one ERROR when
  such an outage starts, with the number of waiting reports
  (``Fault storage unavailable, N report(s) wait and are retried: <reason>``), and one INFO for its
  end (``Fault storage writes resumed, N report(s) wait``). A failed call that only reads also
  starts an outage, for example a timer pass on a closed database. Only a write ends one, at the
  writer's next call that commits a write: a report or a ``ClearFault`` that writes, or a timer
  pass of ``auto_confirm_after_sec`` that finds a fault to confirm. On SQLite such a call took the
  write lock; on PostgreSQL it ran an ``INSERT``, ``UPDATE`` or ``DELETE``, also one that matched
  no row. A call that only reads ends nothing: a timer pass with nothing to confirm, a ``PASSED``
  for a code that is not stored or is ``CLEARED``, a ``ClearFault`` past its deadline before its
  first attempt. The node does not see a recovery that no write tried: when the storage recovers
  and fails again before the next write, the two outages log one ERROR between them.
- ``accepted=false`` means a validation error, answered at once, a report that the storage
  refuses for its own content, for example a row that a trigger or a constraint rejects, or a
  PostgreSQL commit whose outcome is unknown (see `Storage Errors`_). After a refusal for content
  the reports written with it are written one by one: that report fails alone, with an ERROR that
  names its fault code, and the others are stored. A batch whose commit outcome is unknown is
  never sent again by the writer; the node writes a report of it again only when the server says
  it was not committed.
- At most ``report_fault_queue_depth`` distinct reports wait. A report past that gets no answer
  and a WARN (``ReportFault queue full``, at most one per second); its reporter sends it again.
- ``ClearFault`` runs behind the reports that arrived before it, so it never overtakes a report of
  the same fault code. When the storage stays unavailable for ``clear_timeout_sec`` after the
  request, or the time is up before its turn comes, it answers ``success=false`` with the reason
  and is never applied later. It answers at most one storage attempt after ``clear_timeout_sec``:
  the attempt that runs then. On SQLite an attempt does not wait for the write lock. On PostgreSQL
  an attempt waits up to 200 ms for each lock and 2 s for each statement, a new connection up to
  ``connect_timeout`` (default 2 s) for each host address, and a server that went off the network
  up to ``tcp_user_timeout`` (default 5 s).
- A timer pass that the storage refuses because it cannot write logs nothing of its own: the
  outage's ERROR and INFO cover it. It runs again on its next tick. A newer timer pass replaces a
  waiting one and queues behind the requests that arrived before it.
- On shutdown the write in progress ends and its answers are sent before the process exits, also
  to the resends that merge into it meanwhile. Reports that wait get no answer, and their reporters
  send them to the next fault manager. A request that merges into no report gets no answer and a
  WARN (``ReportFault '<code>' gets no answer: the fault manager is shutting down``, at most one
  per second).
- After the storage could not write, the node commits and answers up to
  ``report_fault_queue_depth`` reports at once. A client whose response queue is smaller can miss
  its answer: the fault is stored, and the client's call times out. The
  FaultReporter's queue is ``fault_reporter.delivery.reply_queue_depth`` (100), the gateway's is
  ``fault_manager.reply_queue_depth`` (10). A ROS client that calls ``~/report_fault`` directly
  sets the depth in its own client QoS.

Known limits:

- An answer lost in flight counts once more: the reporter sends a report that is already stored.
- A resend that arrives on shutdown after the last answers were sent gets no answer and counts
  once more at the next fault manager.
- A time-based confirmation, or the startup change of ``HEALED`` faults to ``CLEARED``, whose
  PostgreSQL commit has an unknown outcome is not queued. When the server committed it, the faults
  hold the new status with no audit record, event or capture for that change.
- A PostgreSQL report whose commit has an unknown outcome is lost when the server cannot tell
  whether its transaction committed, or when the node restarts before it decides.
- The gateway's fault triggers send ``ReportFault`` through a transport that waits up to
  ``fault_manager.service_timeout_sec`` (5 s) and holds the gateway's other fault calls meanwhile.
  While the storage cannot write, such a report waits that long. The fault manager keeps it
  queued and stores it later.
- A power cut is not tested. The tests kill the node right after an answer and find the report
  stored after a restart.

PostgreSQL Storage
~~~~~~~~~~~~~~~~~~

PostgreSQL support is off by default. To build it, install ``libpq-dev`` and configure the
package with ``-DPOSTGRES_SUPPORT=ON``. The build downloads libpqxx 7.10.7 from GitHub and links
it statically, so it needs network access at configure time. rosdep installs nothing for it.

.. code-block:: bash

   colcon build --packages-select ros2_medkit_fault_manager --cmake-args -DPOSTGRES_SUPPORT=ON

A build without the option stops at startup when ``storage_type`` is ``postgres``.

- Supported servers: PostgreSQL 14 and newer.
- One database belongs to exactly one fault manager. Fault codes are the primary key, so two fault
  managers on one database merge their faults and delete each other's rosbag rows. Give each fault
  manager its own database, or its own schema with ``options=-csearch_path=<schema>`` in the
  connection string.
- The audit log stays a local SQLite file, see ``audit_log.database_path``.
- The node never logs ``database_url``. It logs host, port, database and user, or the service
  name. Error text from the server is logged and returned with the password from ``database_url``
  or ``PGPASSWORD`` replaced by ``***``.

A wrong configuration stops the node at startup: it logs the reason and exits with code 1. A
server that cannot be reached does not:

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Situation
     - Fault manager
   * - ``database_url`` is not a valid connection string
     - Does not start. The error does not quote the string, because it can hold the password.
   * - The server accepts the connection, but a missing table or index cannot be created (for
       example, the user has no ``CREATE`` privilege), or an existing table lacks a column the
       node uses
     - Does not start. The error is the message of the server.
   * - The server cannot be reached at startup: refused, timeout, unknown host, wrong password,
       missing database or role
     - Starts without storage and logs the reason. Requests try to connect, and the schema is
       created on the first connection that succeeds. Each new connection creates only the tables
       and indexes that are missing, so it does not wait for an open transaction on a table.
   * - The server goes away while the node runs
     - Keeps running. A request that waits for the server fails after ``tcp_user_timeout``, then
       requests try to reconnect.

A wrong password or a missing database counts as unreachable. libpq reports these only as text,
and some of them pass on their own, for example a database that a container creates while it
starts. Values that libpq checks only when it connects, such as ``sslmode=required`` or
``port=abc``, also count as unreachable: the node runs without storage and logs libpq's reason on
every attempt. If the server can be reached only later and then refuses the schema, the node stops
at that point.

Every transaction after startup sets ``lock_timeout`` 200 ms and ``statement_timeout`` 2 s, reads
and the schema check of a new connection included. While an attempt waits for a lock it holds the
storage, so other calls wait up to 200 ms behind it. A read makes one attempt: a lock held by
another session that blocks reads (``ACCESS EXCLUSIVE``, taken for example by ``ALTER TABLE``,
``TRUNCATE``, ``VACUUM FULL`` or ``LOCK TABLE`` without a mode) fails it, and a service with an
error field answers ``Fault storage unavailable``; ``ListFaults`` answers an empty list. The writer
makes one attempt per write, with one connection try: a table lock held by another session fails
the attempt, and the writer tries again, see `Reports While the Storage Cannot Write`_. A capture
write (snapshots, freeze frame, rosbag rows) tries again for 5 s, as on SQLite, and does not hold
the storage between attempts, so ``GetFault`` and ``ListFaults`` answer meanwhile. A capture write
that still finds the lock after 5 s fails and stores none of its rows:

- Snapshots: the ERROR
  ``Capture job for '<code>' threw: store_snapshots gave up waiting: ...``.
  The capture stops there and stores no freeze frame.
- Freeze frame: the ERROR
  ``Capture job for '<code>' threw: store_freeze_frame gave up waiting: ...``.
- Rosbag rows: the WARN
  ``Failed to store rosbag metadata for '<bag>' (store_rosbag_files gave up waiting: ...)``.

The startup transactions wait for a lock held by another session without a bound: the schema
creation, the near-miss trim and the reclassification of ``HEALED`` faults, before the node creates
its services. The read of the highest snapshot capture id is bounded like every read. When it fails
at startup, the first capture runs it again; when it fails then, that capture is skipped with the
WARN ``Skipping snapshot capture for fault '<code>': fault storage unavailable``, and the next
capture tries again.

Reads keep their own connection retries below.

When a connection is lost, the node tries twice, 500 ms apart. After a failed round, requests fail
at once for 5 seconds, then the next request tries once more. An attempt waits at most
``connect_timeout`` seconds (default 2) for each host address, so a server that does not answer
holds the node for about 2 seconds every 7 seconds. A host list, or a host name with several
addresses, multiplies that wait. Host name lookup is not part of it; give the address in
``hostaddr`` to skip it.

On an open connection, libpq drops the connection when sent data stays unacknowledged for
``tcp_user_timeout`` milliseconds (default 5000), and TCP keepalive probes start after
``keepalives_idle`` seconds of silence (default 5). This bounds a request to a server that went
off the network. A server process that stops answering while its host still acknowledges packets
is not bounded: the request, and with it the node, waits for that server.

Set these values in ``database_url``; ``PGCONNECT_TIMEOUT`` also sets ``connect_timeout``. With a
libpq service (``service=`` or ``PGSERVICE``) the node adds none of these defaults, so set them in
the service file.

While there is no storage, a service that has an error field answers ``Fault storage unavailable``.
``ReportFault`` requests wait until the server can be reached, and ``ClearFault`` answers
``success=false`` after ``clear_timeout_sec``.
``ListFaults`` has no error field and answers with an empty list. The near-miss trim and the
reclassification of HEALED faults run only at startup, so they are skipped when the server cannot
be reached then. Snapshot capture starts with the first answer of the server. The bags of a fault
cleared while the server cannot be reached are not deleted then.

Report Queue
~~~~~~~~~~~~

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       report_fault_queue_depth: 100       # Requests ~/report_fault holds until read (1-65536)
       clear_timeout_sec: 3.0              # How long ClearFault waits for the storage (0.1-60)

.. list-table::
   :header-rows: 1
   :widths: 25 15 60

   * - Parameter
     - Default
     - Description
   * - ``report_fault_queue_depth``
     - ``100``
     - Requests ``~/report_fault`` holds until the node reads them, and the most distinct reports
       that wait for a write. The same depth applies to the answers that clients have not
       acknowledged yet. Read once at startup; setting it on a running node is refused. A value
       outside 1 to 65536 is clamped to the nearest end with a warning.
   * - ``clear_timeout_sec``
     - ``3.0``
     - How long a ``ClearFault`` waits for a storage that cannot write or behind other writes.
       Then it answers ``success=false`` and is never applied. Read once at startup. A value
       outside 0.1 to 60, or NaN, is clamped with a warning that names the value used. Keep it below
       the gateway's ``fault_manager.service_timeout_sec`` (5 s), or the gateway times out before
       the answer. The gateway side of this is not tested in the fault manager's tests.

Past the depth a report gets no answer: the middleware drops requests the node has not read, or
the node leaves a new distinct report unanswered while that many wait for a write. Size it for the
requests that can arrive at once: a FaultReporter has one request in flight per fault code, and
the OPC UA plugin sends up to 256 buffered reports at once when the fault manager becomes
reachable.

- ``FaultReporter`` sends a dropped report again after ``ack_timeout_sec``.
- graph_watchdog and the gateway's fault triggers report again on their next tick while the
  condition holds.
- The OPC UA plugin reports once per alarm transition, so a dropped report is lost.

A FaultReporter request that waits longer than ``ack_timeout_sec`` is sent again. The copy merges
into the reporter's newest request of that code and counts once, while that request's answer is not
sent and no ``ClearFault`` of the code arrived after it; see
`Reports While the Storage Cannot Write`_.

Debounce Settings
~~~~~~~~~~~~~~~~~

The fault manager uses AUTOSAR DEM-style debounce filtering to prevent fault flapping.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       confirmation_threshold: -1          # Counter threshold to confirm fault
       healing_enabled: false              # Enable auto-healing via PASSED events
       healing_threshold: 3                # Counter threshold to heal fault
       auto_confirm_after_sec: 0.0         # Auto-confirm timeout (0 = disabled)

.. list-table::
   :header-rows: 1
   :widths: 30 12 58

   * - Parameter
     - Default
     - Description
   * - ``confirmation_threshold``
     - ``-1``
     - Number of FAILED events to confirm fault. Negative values mean more events needed.
       Use ``-3`` to require 3 FAILED events before confirmation. Values outside
       -2147483647 to 2147483647 are clamped to the nearest end with a warning.
   * - ``healing_enabled``
     - ``false``
     - When true, PASSED events can heal confirmed faults.
   * - ``healing_threshold``
     - ``3``
     - Counter value at which a fault heals, not a number of events. Healing costs
       ``healing_threshold`` minus the counter the fault confirmed at, so with the
       default ``-1`` it takes four PASSED events. Values outside -2147483647 to 2147483647
       are clamped to the nearest end with a warning.
   * - ``auto_confirm_after_sec``
     - ``0.0``
     - Auto-confirm prefailed faults after this duration. Set to 0 to disable.

.. tip::

   For immediate fault confirmation (no debounce), set ``confirmation_threshold: -1``,
   which is also the default. ``0`` is rejected: the threshold must be strictly
   negative, and the node falls back to ``-1`` with a warning.
   Faults with ``SEVERITY_CRITICAL`` always bypass debounce regardless of this setting.

.. important::

   The counter only moves when an event arrives, so ``confirmation_threshold`` and
   ``healing_threshold`` are tunable only for a reporter that keeps sending events while a
   condition holds. Confirmation needs repeated FAILED; healing needs repeated PASSED.

   A reporter that sends one FAILED when a condition appears and one clear when it goes away
   never sends the second event. ``confirmation_threshold: -3`` then leaves the fault in
   PREFAILED, and the default fault list returns CONFIRMED only, so the fault is never seen.
   Healing has the same shape: it needs ``healing_threshold - confirmation_threshold``
   consecutive PASSED events counted from where the fault confirmed, and only one is sent.

   For such a reporter, leave the confirmation threshold alone and make healing reachable:

   .. code-block:: yaml

      fault_manager:
        ros__parameters:
          confirmation_threshold: -1    # the default; the single FAILED confirms
          healing_enabled: true
          healing_threshold: 0          # heal on the single PASSED

   ``auto_confirm_after_sec`` promotes a fault that stayed PREFAILED for that long and looks
   like it would allow a deeper threshold. It does not: HEALED is latched, leaving that latch
   costs ``healing_threshold - confirmation_threshold`` FAILED events, and a one-event reporter
   sends one. The second occurrence of a fault code would then never confirm again. Filter
   noisy samples in the reporter instead, where the samples are.

Near-Miss Retention
~~~~~~~~~~~~~~~~~~~

A **near miss** is a FAILED report that moved the debounce counter without the fault ending up
CONFIRMED - the fault nearly happened. PASSED reports move the counter in the healing direction
(the fault receding) and are not near misses.

The fault manager appends one entry per near miss to a per-fault-code series, holding the
timestamp, the counter value after the report, the confirmation threshold, the severity, the
reporting source and the fault status the report left behind.

The status matters when reading the series. The HEALED latch holds the status all the way from the
healing threshold down to the confirmation threshold, so reports on the way back into a fault that
does confirm are also near misses by the definition above. Entries recording ``PREFAILED`` are
approaches from a resting state; entries recording ``HEALED`` are a counter walking back down under
the latch. The recorded confirmation threshold belongs to the reporting source, while the counter
is shared by all sources of that fault code, so with per-entity thresholds it is not on its own the
distance to confirmation. The series is **retained when the fault is cleared**, because acknowledging one
fault cycle must not erase how often that code approached confirmation across cycles.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       near_miss:
         max_per_fault: 200                # Entries kept per fault code (0 = unlimited)

.. list-table::
   :header-rows: 1
   :widths: 30 12 58

   * - Parameter
     - Default
     - Description
   * - ``near_miss.max_per_fault``
     - ``200``
     - Near-miss entries retained per fault code. When the bound is reached the **oldest**
       entries are evicted, the same direction as ``snapshots.max_per_fault`` and the rosbag cap:
       a series frozen at boot says nothing about whether the rate of near misses is changing.
       Set to 0 for unlimited, accepting growth with the reporting rate.

.. note::

   The series lives in the ``near_misses`` table of the fault database and is read through the
   storage API (``FaultStorage::get_near_misses``). A database written by an earlier build gains
   the table on first open. There is no service or REST surface for it yet.

Per-Entity Thresholds
~~~~~~~~~~~~~~~~~~~~~

Different subsystems often have different failure characteristics. For example, a lidar
sensor is binary (instant confirmation), while a motor controller may produce transient
errors that need debouncing. Per-entity thresholds let you configure different debounce
policies per reporting entity using longest-prefix matching on ``source_id``.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       # Global defaults (used when no entity-specific match)
       confirmation_threshold: -1
       healing_enabled: false
       healing_threshold: 3

       # Path to YAML file with per-entity overrides
       entity_thresholds:
         config_file: "/etc/ros2_medkit/entity_thresholds.yaml"

The entity thresholds config file uses a simple map of entity path prefixes to
threshold overrides:

.. code-block:: yaml

   # entity_thresholds.yaml
   /sensors/lidar:
     confirmation_threshold: -1    # instant - lidar is binary
     healing_threshold: 1

   /powertrain/motor_left:
     confirmation_threshold: -5    # motor has transients, need 5 events
     healing_threshold: 10

   /safety:
     confirmation_threshold: -1    # instant, never auto-heal
     healing_enabled: false

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Parameter
     - Default
     - Description
   * - ``entity_thresholds.config_file``
     - ``""``
     - Path to YAML file with per-entity threshold overrides. Empty = disabled.

**How matching works:**

- The ``source_id`` is the identifier passed in ``ReportFault`` service requests, typically the
  fully qualified name of the reporting ROS 2 node (e.g., ``/sensors/lidar/front_node``).
  You can inspect actual ``source_id`` values in the ``reporting_sources`` field of existing
  faults via ``GET /api/v1/faults``.
- The ``source_id`` from ``ReportFault`` requests is matched against configured prefixes.
- The **longest matching prefix** wins. For example, ``/sensors/lidar/front`` matches
  ``/sensors/lidar`` over ``/sensors``.
- Unspecified fields in an entity override inherit from the global defaults.
- If no prefix matches, the global defaults apply.
- The config file is loaded once at node startup. Changes require a node restart.

.. note::

   When multiple entities report the same ``fault_code``, each event applies the
   thresholds resolved from that event's ``source_id``. This means the debounce
   behavior follows the reporting entity, not the fault. The debounce counter,
   however, belongs to the fault code, so the two entities share one counter under
   two policies - see `Per-Fault-Code Thresholds`_ for what that does and how to
   settle it. The node warns when it happens.

   ``auto_confirm_after_sec`` is global-only and cannot be overridden per-entity.
   Critical faults skip debounce and confirm on their first occurrence; that is
   built in, not a parameter, so it can be neither disabled nor set per entity.

Per-Fault-Code Thresholds
~~~~~~~~~~~~~~~~~~~~~~~~~

Per-entity thresholds are the right tool when you know which subsystems are noisy but not
which codes they will emit. They have one limit: the debounce counter is kept per
``fault_code``, while the override is chosen per ``source_id``. Two entities reporting one
code therefore share a counter and debounce it under two policies, and the report that
happens to arrive decides the transition:

.. code-block:: text

   motor  (confirmation_threshold=-5) reports OVERHEAT -> counter=-1, PREFAILED
   lidar  (confirmation_threshold=-1) reports OVERHEAT -> counter=-1, CONFIRMED

The motor's policy was bypassed. Per-fault_code thresholds are the layer that removes
that: they are matched on the code itself, so they resolve the same whoever reports.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       # Path to YAML file with per-fault_code overrides
       fault_thresholds:
         config_file: "/etc/ros2_medkit/fault_thresholds.yaml"

The file is a map of fault codes to threshold overrides, the same three fields an entity
override carries:

.. code-block:: yaml

   # fault_thresholds.yaml
   MOTOR_OVERHEAT:
     confirmation_threshold: -5    # five events, whoever reports them
     healing_threshold: 10

   LIDAR_FAIL:
     confirmation_threshold: -1    # instant
     healing_threshold: 1

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Parameter
     - Default
     - Description
   * - ``fault_thresholds.config_file``
     - ``""``
     - Path to YAML file with per-fault_code threshold overrides. Empty = disabled.

**How the layers combine:**

- Three layers, each applied on top of the last: the **global** defaults, then the
  **entity** override whose prefix matches the reporting ``source_id``, then the
  **fault code's** own override. A field a layer does not set is left as the layer below
  had it, so ``fault_code`` > ``source_id`` > global for every field independently.
- Matching on the code is **exact**. A fault code is an identifier, not a path: an entry
  for ``MOTOR`` does not capture ``MOTOR_OVERHEAT`` the way ``/sensors`` captures
  ``/sensors/lidar``.
- A code that is not listed resolves exactly as it did before: entity override if one
  matches, global otherwise. The layer is opt-in and changes nothing on its own.
- Like the entity file, this one is loaded once at node startup. Changes require a restart.
- At startup, a HEALED fault is reclassified to CLEARED when its code has healing disabled.
  The code's entry in this file decides, and the global ``healing_enabled`` applies when the
  entry does not set it. Entity overrides are not used here, because a stored fault belongs
  to its code and can have several sources.

.. note::

   An override that names only some fields settles only those. If ``MOTOR_OVERHEAT`` pins
   ``confirmation_threshold`` but not ``healing_threshold``, the healing direction still
   follows whichever entity reported, and the node still reports the conflict below. Pin
   all three fields to settle a code completely.

**When one code is debounced two ways**

The node resolves the policy for every report, and warns the first time two sources resolve
different policies for one code:

.. code-block:: text

   [WARN] Fault code 'OVERHEAT' is debounced two ways: '/powertrain/motor/left' resolves
   confirmation=-5 healing_enabled=false healing=10, '/sensors/lidar/front' resolves
   confirmation=-1 healing_enabled=true healing=1. The debounce counter belongs to the
   fault code, so whichever source reports decides the transition and the other policy is
   bypassed. Pin confirmation_threshold, healing_enabled and healing_threshold for this code
   in fault_thresholds.config_file.

The warning names both sources and both resolved policies, and is emitted **once per fault
code** for the life of the node, so a busy reporter does not turn it into a log storm. It
is a diagnostic, not an error: the configuration is legal and the fault is still debounced,
just not under a policy an operator chose. Giving the code an entry in
``fault_thresholds.config_file`` that pins all three fields ends it.

Snapshot Configuration
----------------------

Snapshots capture diagnostic data when faults occur.

Basic Snapshot Settings
~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       snapshots:
         enabled: true                     # Enable snapshot capture
         background_capture: false         # Cache configured topics instead of sampling on confirm
         timeout_sec: 1.0                  # Timeout for topic sampling
         max_message_size: 65536           # Max message size in bytes (64KB)
         default_topics: []                # Topics to capture for all faults
         config_file: ""                   # Path to YAML config file
         recapture_cooldown_sec: 60.0      # Min seconds between snapshot captures per fault
         max_per_fault: 10                 # Max snapshots stored per fault code (0 = unlimited)
         capture_pool_size: 2              # Max concurrent capture threads (1-64)
         capture_queue_depth: 16           # Max pending captures before policy applies (1-65536)
         capture_queue_full_policy: reject_newest  # reject_newest | drop_oldest

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Parameter
     - Default
     - Description
   * - ``snapshots.enabled``
     - ``true``
     - Master switch to enable/disable snapshot capture.
   * - ``snapshots.background_capture``
     - ``false``
     - Keep a subscription to every configured topic and capture its latest
       cached message, instead of sampling the topic when the fault confirms.
       A topic the graph does not know yet at startup is checked for once a
       second and subscribed as soon as it appears, so the fault manager may
       start before the nodes whose topics it captures.
   * - ``snapshots.timeout_sec``
     - ``1.0``
     - Timeout for sampling each topic.
   * - ``snapshots.max_message_size``
     - ``65536``
     - Maximum message size to capture (bytes). Larger messages are truncated.
   * - ``snapshots.default_topics``
     - ``[]``
     - List of topics to capture for all faults. Empty entries are ignored.
   * - ``snapshots.entity_default``
     - ``true``
     - Zero-config fallback: when no explicit config matches a fault code,
       capture the reporting source node's own published topics. Set to
       ``false`` to opt out.
   * - ``snapshots.config_file``
     - ``""``
     - Path to YAML file with fault-specific snapshot configurations.
   * - ``snapshots.recapture_cooldown_sec``
     - ``60.0``
     - Minimum seconds between snapshot captures for the same fault code.
       Prevents snapshot storms when a fault is reported repeatedly. Set to 0 to disable.
   * - ``snapshots.max_per_fault``
     - ``10``
     - Maximum number of snapshot rows stored per fault code. One confirmation
       writes one row per configured topic, and those rows are evicted together:
       past the limit the OLDEST capture set is dropped whole. A capture larger
       than the cap is kept anyway rather than torn, since half a freeze frame is
       indistinguishable from topics that were silent. Set to 0 for unlimited.
   * - ``snapshots.retain_on_clear``
     - ``false``
     - Keep a fault's value snapshots when it is acknowledged. ``false`` is the
       historical behaviour: clearing a fault deletes them. Turn it on together
       with ``rosbag.max_bags_per_fault``, or acknowledging leaves the fault
       holding recordings whose matching readings are gone. Independent of
       ``max_per_fault``, which still bounds growth either way.
   * - ``snapshots.capture_pool_size``
     - ``2``
     - Max concurrent capture threads under a fault storm (1 to 64; a value outside the range
       is clamped to the nearest end with a warning). The capture pool is
       shared and created when snapshots **or** rosbag is enabled, so these parameters
       bound both. ``capture_pool_size`` parallelizes freeze-frame snapshot capture
       only; rosbag stays single-writer regardless - correlated faults confirming
       inside one post-roll window share a single recording.
   * - ``snapshots.capture_queue_depth``
     - ``16``
     - Max pending captures before the full-queue policy applies (1 to 65536; a value outside
       the range is clamped to the nearest end with a warning).
   * - ``snapshots.capture_queue_full_policy``
     - ``reject_newest``
     - Policy when the queue is full: ``reject_newest`` or ``drop_oldest``.

A capture subscribes to a latched (reliable, transient-local) topic with the
QoS its publishers offer, so a topic that was published once is captured too.
See :ref:`snapshot-subscription-qos` for the rule in each capture mode and its
limits.

Rosbag Recording
~~~~~~~~~~~~~~~~

Capture continuous rosbag recordings around fault events.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       snapshots:
         rosbag:
           enabled: false                  # Enable rosbag recording
           duration_sec: 5.0               # Pre-fault buffer duration
           duration_after_sec: 1.0         # Post-fault recording duration
           topics: "entity"                # Topic selection: "entity" (default), "config", "all", "explicit"
           include_topics: []              # Additional topics to include
           exclude_topics: []              # Topics to exclude
           exclude_sensor_topics: true     # Auto-exclude image/points/depth/compressed in broad modes
           lazy_start: false               # Start recording on first fault
           format: "mcap"                  # Storage format (default: mcap)
           qos_match: true                 # Match each topic's publisher QoS
           storage_path: ""                # Custom storage path
           max_buffer_mb: 256              # Ring-buffer RAM cap
           max_bag_size_mb: 50             # Max size per bag file
           max_total_storage_mb: 500       # Max total storage
           max_bags_per_fault: 1           # Recordings kept per fault code
           auto_cleanup: true              # Auto-delete old bags

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Parameter
     - Default
     - Description
   * - ``rosbag.enabled``
     - ``false``
     - Enable rosbag recording for snapshots.
   * - ``rosbag.duration_sec``
     - ``5.0``
     - Duration of pre-fault circular buffer.
   * - ``rosbag.duration_after_sec``
     - ``1.0``
     - How long to record after fault. A fault confirming while this window is
       still running attaches to the in-flight recording and shares its bag,
       with one metadata entry per fault. At most 32 faults attach on top of
       the first; any beyond that are recorded in the bag's data but get no
       per-fault entry (logged as a warning). A fault confirming just *after*
       the window closes gets a post-fault-only bag of its own - see
       :ref:`rosbag-recording-lifecycle` below. Setting this to ``0`` disables
       the post-fault window entirely, and with it post-fault-only recordings.
   * - ``rosbag.topics``
     - ``entity``
     - Topic selection mode: ``entity`` (default; write only the faulting node's
       topics + ``/tf`` - a fault attaching to an in-flight recording adds its
       own node's topics from that point on), ``config`` (per-fault), ``all``,
       or ``explicit``.
   * - ``rosbag.exclude_sensor_topics``
     - ``true``
     - In broad modes (``all``/``entity``), auto-exclude high-bandwidth sensor
       topics (image/points/depth/compressed) to bound memory. Excluded topics are
       dropped silently; ``include_topics`` re-adds any you need.
   * - ``rosbag.include_topics``
     - ``[]``
     - Topics to record on top of whatever the selection mode picked. This is
       how a topic dropped by ``exclude_sensor_topics`` is brought back.
   * - ``rosbag.exclude_topics``
     - ``[]``
     - Topics to drop from whatever the selection mode picked.
   * - ``rosbag.storage_path``
     - ``""``
     - Directory the bag files are written to. Empty falls back to the system
       temporary directory, which on most systems is cleared on reboot - set
       this if the bags have to survive one.
   * - ``rosbag.qos_match``
     - ``true``
     - Subscribe with each topic's publisher-offered QoS for faithful capture
       instead of forcing best-effort.
   * - ``rosbag.format``
     - ``mcap``
     - Bag storage format: ``mcap`` (default; opens directly in Foxglove and
       Lichtblick) or ``sqlite3`` (also what an unknown format string lands
       on). Neither is privileged: whichever is configured, an unavailable
       plugin falls back automatically to the other one, and capture disables
       itself only if neither loads. Both plugins are runtime dependencies of
       ``ros2_medkit_fault_manager``.
   * - ``rosbag.max_buffer_mb``
     - ``256``
     - Ring-buffer RAM cap; oldest buffered messages drop past it.
   * - ``rosbag.lazy_start``
     - ``false``
     - Start recording only when first fault occurs.
   * - ``rosbag.max_bag_size_mb``
     - ``50``
     - Maximum size per rosbag file (MB). A recording past it is split into
       several storage files. A warning is logged at startup when this is larger
       than ``max_total_storage_mb``.
   * - ``rosbag.max_total_storage_mb``
     - ``500``
     - Maximum total storage for all rosbags (MB). A recording shared by a
       burst of faults counts once towards the total, and eviction removes a
       whole burst's bag at a time (oldest first). The recording that was just
       stored is never evicted by its own sweep. If it alone is larger than the
       limit it is kept, a warning is logged, and the storage stays over the
       limit until a newer recording replaces it.
   * - ``rosbag.max_bags_per_fault``
     - ``1``
     - How many recordings one fault code keeps. Past the cap the oldest is
       unlinked, so the default reproduces the historical behaviour exactly: a
       new recording replaces the previous one. ``0`` means unlimited, bounded
       only by ``max_total_storage_mb``. ``3`` is a reasonable value for a fault
       that flaps - see the note below before raising it.
   * - ``rosbag.auto_cleanup``
     - ``true``
     - Delete a fault's bags when the fault is cleared. A recording shared by a
       burst survives until the last fault referencing it clears. Has no effect
       once ``max_bags_per_fault`` is anything other than ``1``: a history someone
       configured must not be what an acknowledgement takes away, so the cap
       governs retention there instead.

.. note::

   ``max_bags_per_fault`` is a **fairness** knob, not a depth knob.
   ``max_total_storage_mb`` is the real disk bound and eviction across it is
   global and oldest-first, so a fault that flaps often enough will consume the
   budget and push out every other fault's black box. Raise the per-fault cap
   when you need the history of a specific intermittent fault; raise the total
   budget with it if other faults still need theirs.

   The cap keeps the newest recordings and evicts the oldest, the same direction
   as ``snapshots.max_per_fault``. Refusing a NEW recording instead would mean a
   technician standing next to a machine faulting right now downloads a bag from
   three days ago.

   ``snapshots.recapture_cooldown_sec`` (default 60 s) gates the capture job as a
   whole, rosbags included, so it puts a floor under how fast a history can grow:
   a fault that returns sooner than the cooldown keeps ONE recording however high
   this cap is. That is the fast-flapping fault the cap exists for, so lower the
   cooldown when you raise the cap. The fault manager logs a warning at startup
   when the two are configured against each other.

.. _rosbag-recording-lifecycle:

Recording Lifecycle and the Window Boundary
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Only one recording is open at a time: there is one ring buffer, one bag writer and
one post-fault window per fault manager. That single-writer design decides what a
fault gets depending on *when* it confirms relative to the previous fault's
``duration_after_sec`` window.

**While no recording is open, with history buffered.** Messages accumulate in the
ring buffer. A confirmation flushes the whole buffer into a new bag and, if
``duration_after_sec > 0``, keeps that bag open for the post-fault window. The
result is a full bag: pre-fault history plus post-fault response.

**Inside an open window.** The confirming fault attaches to the in-flight
recording and shares its bag, getting its own metadata entry (see
``duration_after_sec`` above). Nothing is buffered while a window is open -
incoming messages are written straight to the open bag.

**While no recording is open, with the buffer empty.** A fault confirming here has
no pre-fault history to write. It gets a **post-fault-only bag**: a recording of its
own containing just its ``duration_after_sec`` window. It is a normal recording in
every other respect, so a further fault of the burst attaches to it as usual.

The usual way to reach it is right after a window closes. The flush that opened the
previous recording moved the whole buffer out, and everything published during its
window went into that bag rather than back into the buffer, so the fault confirming
in that moment - typically the second fault of a burst - has nothing to write. A
fault confirming before any captured topic has published, just after startup or with
``lazy_start``, finds the same empty buffer and gets the same bag. Either way the
fault manager logs the cause:

.. code-block:: text

   No pre-fault data buffered for fault 'BRAKE_PRESSURE_LOW' - recording post-fault window only

**How often this case actually arises depends on** ``topics``. The broad modes -
``all``, ``auto`` and ``entity``, which is the default - subscribe to everything on
the graph, and that includes ``/fault_manager/events``. Reporting a fault publishes
an event there, so the buffer is refilled by the act of reporting and the next fault
of the burst usually finds history rather than an empty buffer. The empty-buffer case
belongs mainly to a narrowed capture: ``explicit``, a topic list, ``config``, or a
broad mode with ``/fault_manager/events`` in ``exclude_topics``.

With ``duration_after_sec: 0`` there is no window to record into and no history to
write, so such a fault gets no bag at all (also logged). If the bag cannot be
written (unwritable ``storage_path``, missing storage backend), no recording is
opened and no metadata entry is stored.

A capture never leaves a row pointing at a bag that is not there, and never leaves a
bag that no row points at. If the metadata cannot be stored, the recording is
discarded with it: nothing could reach that bag anyway, since retrieval is keyed by
fault code and the quota is computed from rows, so it would sit on disk unreachable
and uncounted. If the quota sweep that follows fails instead, the bag and its rows
both stay - the sweep is about the whole store, not about this recording, and it
runs again on the next capture.

A post-fault-only bag on a quiet or heavily filtered system can contain zero
messages. It still finalises normally on both ``mcap`` and ``sqlite3``, is listed
by the bulk-data endpoints and can be downloaded; only its payload is empty.

**What a closed recording contains.** The recording directory holds the storage
files rosbag2 wrote, its ``metadata.yaml``, and a ``manifest.json`` the fault
manager writes once the writer is closed and before the recording is listed. The
manifest names the storage files in ``metadata.yaml`` order, each with its size
and sha256, and their total size. It is written to a temporary file and renamed
into place, and it is never rewritten. Hashing reads every file once, so closing a
large recording takes that much longer. If the manifest cannot be written, a
warning is logged and the recording is still listed, without one. Recordings made
before this feature have no manifest and get none.

**Recording names are unique.** A recording directory is named
``fault_<code>_<milliseconds>``. When that name is already taken, the timestamp is
moved on by one millisecond until a free name is found, so a new recording never
opens inside an earlier one's directory, and a capture that fails to open removes
only the directory it created itself.

**What ``duration_sec`` on a stored bag means.** The value returned by
``~/get_rosbag`` and the gateway's bulk-data listing is the span the recording was
open, not the configured windows. It is a *recording* span, not a *content* span:
the zero-message bag above still reports its window rather than ``0.0``, because
"the black box covered these seconds and nothing was published" is the useful
statement and a bare zero would be indistinguishable from a broken artifact. A
post-fault-only bag therefore reports roughly ``duration_after_sec``, and a bag
flushed from a buffer that never filled reports the history it holds plus its
window. The span can also *exceed* ``duration_sec + duration_after_sec``, because pruning is
driven by message arrival rather than by a timer: when **every** captured topic goes
quiet nothing prunes, and the buffer keeps its last window until the next
confirmation flushes it. That is deliberate - a black box should keep the final
messages before everything stopped. Note the condition: a single captured topic that
goes quiet while others keep publishing is pruned like anything else, because each
arrival prunes the whole buffer by age.

.. seealso::

   :doc:`/tutorials/snapshots` for detailed snapshot configuration examples.

Audit Log
---------

An append-only, hash-chained record of fault state transitions, for deployments
that have to show afterwards what the fault state was and when it changed. Off
by default: with it off there is no table, no file and no write cost.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       audit_log:
         enabled: false
         transitions: "all"
         retention_max_records: 0
         fail_closed: false
         database_path: ""

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Description
   * - ``audit_log.enabled``
     - ``false``
     - Turn the audit log on.
   * - ``audit_log.transitions``
     - ``"all"``
     - Which transitions are recorded: ``all`` (occurred, confirmed, healed, cleared) or
       ``confirmed_only``. Any other value falls back to ``all`` with a warning.
   * - ``audit_log.retention_max_records``
     - ``0``
     - Seal and prune the oldest segment once the log passes this many records.
       ``0`` disables rotation, and a negative value is refused with a warning
       and treated as ``0``.
   * - ``audit_log.fail_closed``
     - ``false``
     - Re-raise a failed audit append as a hard error instead of carrying on.
       Note what this does and does not do: it does NOT roll back the fault
       state change that triggered the transition, because that change has
       already committed to the separate fault-store database and the two
       databases cannot be made atomic. It signals a broken audit chain so an
       operator has to act. Off by default so the audit can never block fault
       processing.
   * - ``audit_log.database_path``
     - ``""``
     - Where the audit database lives. Empty puts it beside the fault database,
       or in memory when the fault store is in memory or of an unknown type. With
       ``storage_type: postgres`` it is a local SQLite file ``fault_audit.db`` next to
       ``database_path``, so the audit trail stays on the robot.

Correlation Configuration
-------------------------

Fault correlation identifies root causes and filters symptom faults.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       correlation:
         config_file: "/path/to/correlation_rules.yaml"
         cleanup_interval_sec: 5.0         # Interval for cleanup tasks

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Parameter
     - Default
     - Description
   * - ``correlation.config_file``
     - ``""``
     - Path to YAML file defining correlation rules.
   * - ``correlation.cleanup_interval_sec``
     - ``5.0``
     - Interval for running correlation cleanup tasks.

.. seealso::

   :doc:`/tutorials/fault-correlation` for correlation rule syntax and examples.

Complete Example
----------------

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       # Storage
       storage_type: "sqlite"
       database_path: "/var/lib/ros2_medkit/faults.db"
       database_url: ""

       # Debounce for a reporter that repeats its events while a condition holds:
       # three FAILED events confirm, and four PASSED events heal from there.
       # For a reporter that sends one event per transition, use -1 with
       # healing_threshold 0 instead - see the note under Debounce Settings.
       confirmation_threshold: -3
       healing_enabled: true
       healing_threshold: 3

       # Per-entity debounce overrides
       entity_thresholds:
         config_file: "/etc/ros2_medkit/entity_thresholds.yaml"

       # Per-fault_code debounce overrides (applied on top of the entity ones)
       fault_thresholds:
         config_file: "/etc/ros2_medkit/fault_thresholds.yaml"

       # Snapshots
       snapshots:
         enabled: true
         background_capture: true
         timeout_sec: 2.0
         max_message_size: 131072
         recapture_cooldown_sec: 60.0
         max_per_fault: 10
         default_topics:
           - /diagnostics
           - /rosout
         config_file: "/etc/ros2_medkit/snapshot_config.yaml"
         rosbag:
           enabled: true
           duration_sec: 10.0
           duration_after_sec: 2.0
           topics: "config"
           max_bag_size_mb: 100
           max_total_storage_mb: 1000
           auto_cleanup: true

       # Correlation
       correlation:
         config_file: "/etc/ros2_medkit/correlation_rules.yaml"
         cleanup_interval_sec: 10.0

See Also
--------

- :doc:`/tutorials/snapshots` - Diagnostic snapshot configuration
- :doc:`/tutorials/fault-correlation` - Fault correlation rules
- :doc:`/api/messages` - Message definitions (Fault.msg, FaultEvent.msg)
- :doc:`/design/ros2_medkit_fault_manager/index` - FaultManager architecture
