Fault Manager Configuration
===========================

The ``ros2_medkit_fault_manager`` node aggregates and manages faults from multiple sources.
By default one fault code is one record, shared by all the sources that report it. A code
can be switched to one record per reporting source, see `Record Identity per Fault Code`_.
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

A SQLite database written by an earlier release is migrated in place on the first open: every row
becomes the shared record of its code (owner ``*``). The migration is one way. To keep a way back, stop
the fault manager before the upgrade and copy ``faults.db`` together with ``faults.db-wal`` and
``faults.db-shm``.

Storage Errors
~~~~~~~~~~~~~~

A request that the storage refuses fails alone, and the node keeps running. Examples: a read
fails, or PostgreSQL rejects a statement. Every write is one transaction, and it reads the faults it
announces in that same transaction: a refused write changes nothing, and the event, audit records and
capture of a committed write need no later read. The one exception is a PostgreSQL commit whose
outcome is unknown, described below for ``ReportFault`` and ``ClearFault``, and in
`PostgreSQL Storage`_ for the metadata of a recording. A storage that cannot write now delays ``ReportFault`` and ``ClearFault`` instead, see
`Reports While the Storage Cannot Write`_.

- A service that has an error field answers ``success=false`` and ``Fault storage unavailable:``
  with the reason. A read that fails is answered this way too, never as "not found" or as an
  empty result. ``DeleteRosbag`` also sets ``error_code`` to ``storage_unavailable``.
  ``ReportFault`` answers ``accepted=false`` only for a validation error, a report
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
  the later reports of its record and the later clears of its code wait, as in an outage, so the
  events of one record are applied in arrival order. A clear waits for every record of its code,
  because a ``ClearFault`` without a ``source_id`` picks its record from the status of all of them.
  A ``PASSED`` goes through the writer while any write is queued. The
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
- With ``audit_log.fail_closed`` set, a failed audit append still ends the process. The one
  exception is the event of ``DeleteRosbag``: that delete is refused, and nothing is deleted.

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
- A request is a resend, and merges into the client's newest request of the same fault record
  (the code, and the source for a ``per_source`` code), when it is identical to that request in all
  five fields (``fault_code``, ``event_type``, ``severity``, ``description``, ``source_id``), that
  request's answer is not sent yet, and no ``ClearFault`` of the code arrived after it. The earlier
  request can be waiting, being written, or written with its answer not yet sent. Only the newest
  request of the client is answered. Requests of different clients never merge, and a report of
  another record between a request and its resend does not end the merge. Any other request is a
  new event: a resend that crosses a ``ClearFault`` of its code, of any record of it, or follows a
  different report of the same client and record, counts again. A ``ClearFault`` that is not
  applied ends the merge too: during a storage stall, a clear that fails at its deadline still
  makes the client's later resends of that code count as a new event, so the fault can confirm
  early. A ``ClearFault`` whose PostgreSQL commit has an
  unknown outcome ends it the same way. No report is lost.
- A ``PASSED`` for a record that the storage does not hold or holds as ``CLEARED`` writes nothing.
  When no request of that record and no clear of its code waits in the writer, and no PostgreSQL
  write of unknown commit outcome waits to be decided, it does not enter the queue: it answers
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
  the same fault code. It clears one record: without a ``source_id``, a code with several active
  records answers ``success=false`` with ``ambiguous`` at once, and a code with no record answers
  ``not found`` at once. When the storage stays unavailable for ``clear_timeout_sec`` after the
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
  This can happen just after a start: the node can get a request before it has discovered the
  reporter that waits for the answer (``failed to send response`` in the log). A FaultReporter sends
  the reports that waited for the node ``ack_timeout_sec`` or more after it appears, which makes this
  rare. A new fault code is sent at once.
- A resend of one record that crosses a ``ClearFault`` of another record of its code counts once
  more: the clear's record is known only when it runs, so it ends the merges of every record of
  its code.
- A resend that crosses a clear or a heal of its record's correlation root still merges: the
  cascade reaches the record only when it runs, after the resend arrived. The resend writes
  nothing, so the record stays ``CLEARED`` until its next report.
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
- One database belongs to exactly one fault manager. A fault record is keyed by its code and owner,
  so two fault managers on one database merge their faults and delete each other's rosbag rows. Give each fault
  manager its own database, or its own schema with ``options=-csearch_path=<schema>`` in the
  connection string.
- A ``snapshots.rosbag.storage_path`` belongs to one fault manager too: two fault managers on one
  ``storage_path`` remove each other's store marker.
- A database written by an earlier release is migrated in place on the first connection: the
  primary keys on the fault code become unique indexes over (fault_code, owner), and every row
  becomes the shared record of its code (owner ``*``). It runs in one transaction, so a failure
  leaves the tables as they were. The migration is one way: a copy taken with ``pg_dump`` before
  the upgrade is the only way back.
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

A connection lost during the commit of a recording's metadata keeps the recording, because its row
may be stored. If the row was not stored, the directory stays on disk, not listed and not counted
against ``snapshots.rosbag.max_total_storage_mb``, until it is removed by hand. If the row was stored, the directories of the recordings its cap removed stay with no row too, until they are removed by hand. When the connection
is lost while ``GetRosbag`` or ``ListRosbags`` removes the rows of a recording whose directory is
gone, the node keeps running: ``GetRosbag`` answers that the file is missing, ``ListRosbags``
answers without that recording, and the next request removes what is left.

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

- ``FaultReporter`` sends a dropped report again after ``ack_timeout_sec``, then with waits that grow
  to ``max_backoff_sec``, until it is answered. Reports made while no fault manager runs wait in
  the reporter; see the ``ros2_medkit_fault_reporter`` README.
- graph_watchdog and the gateway's fault triggers report again on their next tick while the
  condition holds.
- The OPC UA plugin reports once per alarm transition, so a dropped report is lost.

A FaultReporter request that waits longer than ``ack_timeout_sec`` is sent again. The copy merges
into the reporter's newest request of that record and counts once, while that request's answer is
not sent and no ``ClearFault`` of the code arrived after it; see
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
   The bypass (``critical_immediate_confirm`` in the debounce config, on by default and not a ROS
   parameter) depends on the record's identity. A record shared by all sources of a code (the
   default) bypasses debounce on the severity of the **report**. A ``per_source`` record bypasses it
   on its **stored** severity, the highest ever reported for that record, so after a CRITICAL
   occurrence is cleared, one WARN report from the same source confirms the next occurrence at once,
   and the record shows CRITICAL. The same holds for a FAILED report on a HEALED CRITICAL
   ``per_source`` record: the latch does not hold it back.

.. note::

   A FAILED report whose severity differs from the stored severity of its ``per_source`` record is
   logged as a warning naming the code, both severities and the source. A source should report one code
   with one severity, so the warning points at a misconfigured reporter. It is logged once per
   code, source and reported severity until the record is cleared or the node restarts, so a
   reporter that repeats the report at a high rate produces one line.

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

The fault manager appends one entry per near miss to the series of the fault record it moved (one
series per record: per fault code, or per fault code and reporting source for a ``per_source``
code), holding the timestamp, the counter value after the report, the confirmation threshold, the
severity the report carried (not the stored severity of the record), the reporting source and the
fault status the report left behind.

The status matters when reading the series. The HEALED latch holds the status all the way from the
healing threshold down to the confirmation threshold, so reports on the way back into a fault that
does confirm are also near misses by the definition above. Entries recording ``PREFAILED`` are
approaches from a resting state; entries recording ``HEALED`` are a counter walking back down under
the latch. The recorded confirmation threshold belongs to the reporting source, while the counter
is shared by all sources of a shared record, so with per-entity thresholds it is not on its own the
distance to confirmation (a ``per_source`` record has one source, and it is). The series is
**retained when the fault is cleared**, because acknowledging one fault cycle must not erase how
often that record approached confirmation across cycles.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       near_miss:
         max_per_fault: 200                # Entries kept per fault record (0 = unlimited)

.. list-table::
   :header-rows: 1
   :widths: 30 12 58

   * - Parameter
     - Default
     - Description
   * - ``near_miss.max_per_fault``
     - ``200``
     - Near-miss entries retained per fault record. When the bound is reached the **oldest**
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
   however, belongs to the record, and the record of a code is shared by all its
   sources unless the code is ``per_source``, so the two entities share one counter
   under two policies - see `Per-Fault-Code Thresholds`_ for what that does and how to
   settle it. The node warns when it happens.

   ``auto_confirm_after_sec`` is global-only and cannot be overridden per-entity.
   Critical faults skip debounce and confirm on their first occurrence; that is
   built in, not a parameter, so it can be neither disabled nor set per entity.

Per-Fault-Code Thresholds
~~~~~~~~~~~~~~~~~~~~~~~~~

Per-entity thresholds are the right tool when you know which subsystems are noisy but not
which codes they will emit. They have one limit: the debounce counter is kept per record, and
a code's record is shared by all its sources, while the override is chosen per ``source_id``.
Two entities reporting one code therefore share a counter and debounce it under two policies,
and the report that happens to arrive decides the transition:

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
override carries, plus ``per_source`` (see `Record Identity per Fault Code`_):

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
different policies for the shared record of one code:

.. code-block:: text

   [WARN] Fault code 'OVERHEAT' is debounced two ways: '/powertrain/motor/left' resolves
   confirmation=-5 healing_enabled=false healing=10, '/sensors/lidar/front' resolves
   confirmation=-1 healing_enabled=true healing=1. The debounce counter belongs to the shared
   record of the fault code, so whichever source reports decides the transition and the other
   policy is bypassed. Pin confirmation_threshold, healing_enabled and healing_threshold for
   this code in fault_thresholds.config_file, or set per_source: true there to give each source
   its own record.

The warning names both sources and both resolved policies, and is emitted **once per fault
code** for the life of the node, so a busy reporter does not turn it into a log storm. It
is a diagnostic, not an error: the configuration is legal and the fault is still debounced,
just not under a policy an operator chose. Giving the code an entry in
``fault_thresholds.config_file`` that pins all three fields, or ``per_source: true``, ends it.
A ``per_source`` code has one source per record and never warns.

Record Identity per Fault Code
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

A fault record is identified by the pair (``fault_code``, owner). By default a code has **one record
shared by all its reporting sources**: a FAILED from any source moves the one debounce counter, a
PASSED from any source moves it back, ``reporting_sources`` lists every source that reported, and a
clear ends the whole record. The shared record is owned by the reserved id ``*``.

``per_source: true`` on a code's entry in ``fault_thresholds.config_file`` gives each reporting
source **its own record** of that code, owned by the ``source_id`` of its reports. Each record has its
own status, debounce counter, ``occurrence_count``, severity, snapshots, near-miss series and
recordings, and is cleared and healed on its own.

.. code-block:: yaml

   # fault_thresholds.yaml
   BATTERY_LOW:
     per_source: true            # one record per reporting source
     confirmation_threshold: -3

   ESTOP:
     confirmation_threshold: -1  # per_source absent: one record shared by all sources

- ``per_source`` is a YAML boolean, ``true`` or ``false``. Absent means ``false``, and so does a code
  with no entry. Any other value (``yes``, ``3``) rejects the whole file with an error, the same as
  any other malformed value in it. Entity overrides do not carry the key.
- ``ReportFault`` refuses ``*`` as a ``source_id``, because it names the shared record.
- The services that act on one record (``ClearFault``, ``GetFault``, ``GetSnapshots``, ``GetRosbag``)
  take a ``source_id``. It names the record it owns (``*`` for the shared one). When no record has
  that owner, or the owned record is ``CLEARED`` while the code now sends that source's reports to
  another record, it names the record that source reports into, so a client that knows only a
  reporting source still reaches the shared record of a default code. An empty ``source_id`` applies
  to the one record of the code that is not ``CLEARED``. With several active records, a code
  configured shared means its shared record only while that record is active; otherwise the call is
  refused as ``ambiguous:``, and an old per-source record left from before a switch to shared is
  reached with its ``source_id``. With no active record, a shared code means its shared record and a
  code with one record means that one.
- A record belongs to an entity when the entity is one of its ``reporting_sources``.
- The file is read at startup. When a code is switched between the two modes, the records already
  stored keep the identity they were written with, and new reports go to the configured one. The
  node logs one warning per code that holds active records of the other identity, naming the
  code, its configured mode and the owners found. Nothing stored is rewritten.
- A database written when every code was one record opens with each row as the shared record of its
  code, keeping its ``reporting_sources``, with its snapshots, freeze frame, recordings and near
  misses attached to it.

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
         recapture_cooldown_sec: 60.0      # Min seconds between snapshot captures per fault record
         max_per_fault: 10                 # Max snapshots stored per fault record (0 = unlimited)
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
     - Minimum seconds between snapshot captures for the same fault record.
       Prevents snapshot storms when a fault is reported repeatedly. Set to 0 to disable.
       Per-source records of one code that confirm while the code's capture is queued or
       running share it: it is sampled once and every record lists it under its own owner. A
       record confirming after the capture was written gets a capture of its own.
   * - ``snapshots.max_per_fault``
     - ``10``
     - Maximum number of snapshot rows stored per fault record. One confirmation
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
     - Which capture a full queue drops among the captures with the lowest priority, the new one
       included: ``reject_newest`` the newest (the new capture when it ties), ``drop_oldest`` the
       oldest. Each drop logs one WARN with the fault code and the priority. Without valid retention
       rules every priority is ``0``, so ``reject_newest`` drops the new capture and ``drop_oldest``
       the oldest waiting one. See the capture queue under Rosbag Retention Rules.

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
           max_bags_per_fault: 1           # Recordings kept per fault record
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
     - Duration of pre-fault circular buffer, measured on the steady clock: a
       wall-clock step neither empties it nor keeps a message past it. The bag
       records each message's wall-clock receipt time.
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
       this if the bags have to survive one. With it empty, the next start
       removes the rows of the recordings a reboot deleted.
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
     - Ring-buffer RAM cap; oldest buffered messages drop past it. The kept messages
       of latched topics count towards it (see :ref:`rosbag-recording-lifecycle`).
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
       whole burst's bag at a time. Without retention rules eviction goes
       oldest first and the recording that was just stored is never evicted by
       its own sweep: if it alone is larger than the limit it is kept, a
       warning is logged, and the storage stays over the limit until a newer
       recording replaces it. With retention rules eviction follows their
       ranked order and ``over_quota: drop`` can drop the new recording. While
       their configuration is invalid nothing is evicted and a new recording
       that does not fit is dropped. See :ref:`rosbag-retention-rules`.
   * - ``rosbag.max_bags_per_fault``
     - ``1``
     - How many recordings one fault record keeps. Past the cap the oldest is
       unlinked, so the default reproduces the historical behaviour exactly: a
       new recording replaces the previous one. ``0`` means unlimited, bounded
       only by ``max_total_storage_mb``. ``3`` is a reasonable value for a fault
       that flaps - see the note below before raising it. A retention rule's
       ``max_bags`` replaces it for the fault codes the rule covers (see Rosbag
       Retention Rules below).
   * - ``rosbag.auto_cleanup``
     - ``true``
     - Delete a fault's bags when the fault is cleared. A recording shared by a
       burst survives until the last fault referencing it clears. Deletes only
       for a fault whose cap is exactly ``1`` (its rule's ``max_bags``, else
       ``max_bags_per_fault``): a history someone configured must not be what
       an acknowledgement takes away, so the cap governs retention there instead.
       A retention rule's ``on_cleared`` replaces it for the fault codes the rule
       covers (see Rosbag Retention Rules below).

.. note::

   ``max_bags_per_fault`` is a **fairness** knob, not a depth knob.
   ``max_total_storage_mb`` is the real disk bound and eviction across it is
   global and oldest-first (without :ref:`retention rules <rosbag-retention-rules>`),
   so a fault that flaps often enough will consume the budget and push out every
   other fault's black box. Raise the per-fault cap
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
   when the two are configured against each other: a cooldown above 0 with
   ``max_bags_per_fault`` or, with a valid retention configuration, a rule's
   ``max_bags`` other than 1 (the line names one such rule).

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
result is a full bag: pre-fault history plus post-fault response. Messages that
arrive while the buffer is being written go into the same bag. The recording and the
fault's snapshot are taken side by side, so a snapshot that waits for silent topics
costs the recording none of its history.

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

**Latched topics.** A transient-local topic such as ``/tf_static`` or a map is
published once and then stays silent, so its message leaves the ring buffer after
``duration_sec``. The fault manager keeps the latest messages of every topic it
subscribes to as transient-local (all publishers offer it and ``qos_match`` is on)
and writes them at the start of each bag that covers the topic, a post-fault-only bag
included, stamped with the start of that bag. For a fault that attaches to an open
recording they are written as it attaches, if the bag did not cover the topic before; a
recording that ends at that moment can miss some of them.
Of each topic the newest messages are kept, without gaps: up to 100 while they fit in
1 MiB, or the newest one alone if it is larger. They count towards ``max_buffer_mb``
and use at most half of it, so a message larger than that half is not kept, nor are
the older ones it replaces.

With ``duration_after_sec: 0`` there is no window to record into and no history to
write, so such a fault gets no bag at all (also logged). If the bag cannot be
written (unwritable ``storage_path``, missing storage backend), no recording is
opened and no metadata entry is stored.

A capture never leaves a row pointing at a bag that is not there, and never leaves a
bag that no row points at, except after a connection lost during the commit with PostgreSQL
(see `PostgreSQL Storage`_) and when the removal of a discarded bag fails (logged with the
path). If the metadata cannot be stored, the recording is
discarded with it: nothing could reach that bag anyway, since retrieval is keyed by
fault code and the quota is computed from rows, so it would sit on disk unreachable
and uncounted. If the quota sweep that follows fails instead, the bag and its rows
both stay - the sweep is about the whole store, not about this recording, and it
runs again on the next capture.

A post-fault-only bag on a quiet or heavily filtered system can contain zero
messages. It still finalises normally on both ``mcap`` and ``sqlite3``, is listed
by the bulk-data endpoints and can be downloaded; only its payload is empty.

**Recordings whose directory is gone.** At startup, before it serves requests and also with rosbag
capture off, the fault manager reads every rosbag row and the saved store id once, and looks for the
directory of each recording. With rosbag capture off, ``storage_path`` is not declared and the check
reads it from the parameter overrides.

**The store marker.** A set ``storage_path`` holds an empty file ``.ros2_medkit_rosbag_store.<id>``,
and the fault database saves the same id (table ``rosbag_store``, in SQLite and in PostgreSQL). The
marker tells the disk the rows were written to from anything else at that path, for example the bare
mount point of a disk that is not mounted. When the storage is available without its marker (an empty
store, or a store from before the marker), the fault manager creates the marker and then saves the
id: at the start when it found a recorded directory in ``storage_path``, otherwise when the first
recording is stored, next to that recording.
A path with no recorded directory can be the bare mount point of a disk that is mounted later. It never creates the marker while the storage is unavailable.
An empty ``storage_path`` writes to the system temp directory, which a reboot usually empties: it
gets no marker, and a start removes the rows of every recording whose directory is gone there. A ``storage_path`` set to the temp directory itself (for example ``/tmp``)
is a set path: after a reboot that emptied it, the start finds no marker and reports the storage
unavailable.

**Available or unavailable.** With an empty ``storage_path`` or no rows, the storage is available.
With a saved id, it is available only when the marker of that id exists; a recorded directory found
at the path does not count. A store from before the marker (rows, no saved id) is available when at
least one recorded directory exists. When none exists, the start saves a new store id, writes no
marker and starts unavailable, on any filesystem: the path can be a bare mount point, and in a
container every bind mount or volume is another filesystem than ``/`` even when the host disk behind
it is not mounted. The ERROR names the marker to create
(``touch <storage_path>/.ros2_medkit_rosbag_store.<id>``) and the fault description names it too.
Later starts check only that marker, so a recording made on a bare mount point never counts as the
disk.

**A moved storage_path.** When the start finds recorded directories and no stored row names a
directory in ``storage_path`` (the path was changed and the database and the old recordings were
kept), the storage is available without its marker: the recordings are served where they are, and
one INFO says so. A row in ``storage_path`` whose directory is not found keeps the usual check, so
a new path whose disk is not mounted is still unavailable. Only a directory found in ``storage_path`` itself writes the marker at the start;
otherwise the first recording stored in the new path writes it. When no recorded directory is
found anywhere, the new path is unavailable like any other: the ERROR names the marker to create
to take the new path as it is.

An available start removes the rows of every recording whose
directory is gone. An unavailable one removes nothing: one ERROR names ``storage_path``, the reason
(the marker named with the store id is missing, the path holds the marker of another store, the
marker cannot be looked up, or no recorded directory exists when the new id of a store from before the
marker could not be saved) and the number of rows, and the fault manager reports the fault ``ROSBAG_STORAGE_UNAVAILABLE`` (severity
``CRITICAL``, source the fault manager node, description the text of the ERROR before its advice).
That fault starts no capture. Clearing it does not end the unavailable state. A report of it that
is not in the report queue yet is dropped, also when the clear is announced late, after a
PostgreSQL commit of unknown outcome; a report of it that enters the queue while the clear waits
there or is being written is written after the clear, so the fault is ``CONFIRMED`` again. When the rows or the store id cannot be read at startup (a PostgreSQL
server that cannot be reached), one WARN is logged and the check waits for the storage: until it
runs, no rule removes a recording and ``GetRosbag`` and ``ListRosbags`` keep the rows of the
directories they do not find. The check runs once the storage answers, at the next own-fault pass
(every second) or the next ``GetRosbag`` or ``ListRosbags`` call, and then decides as at startup,
from the rows stored before the fault manager started: a recording made while the check waits is
left out, so it never counts as finding the store.
With rosbag capture off, a ``storage_path`` override of another type than a string stops the start
with exit code 1, as the declaration does with capture on. A lookup that fails (no
permission, an I/O error, a symbolic link loop) finds nothing and proves nothing: such a recording is
not removed and, while the storage is unavailable, is kept like the recordings that are gone; a
marker that cannot be looked up makes the storage unavailable. ``GetRosbag`` answers that the file
cannot be looked up, and ``ListRosbags`` leaves it out with one WARN per call and names it in
``unavailable_recording_ids``.

After startup, ``GetRosbag`` and ``ListRosbags`` remove the rows of a recording whose directory is
gone when they meet it. While the storage is unavailable they keep those rows: ``ListRosbags`` leaves
them out of the list and names them in ``unavailable_recording_ids``, and ``GetRosbag`` answers that
the file is not on disk. The gateway answers ``503`` for such a recording, never the ``404`` that
says the recording does not exist, and its listing names the recording in ``x-medkit.errors``. To recover, mount the
disk. The first ``GetRosbag`` or ``ListRosbags`` call that finds the marker of the store id clears the
fault; for a store from before the marker, the first call of that run that finds the directory of a
recording the start did not find first creates the marker of the id the start saved, then clears the
fault too. A marker that cannot be created is retried every second. A
clear that the database refuses fails that call,
and the fault manager retries the clear on a one-second timer until it succeeds. That call also
removes the rows of every recording whose directory is missing, as a start that finds the storage
available does. This includes the recordings written while the disk was not mounted: the mount hides
them, so they cannot be served and do not take space on the disk. Their directories stay on the
filesystem under the mount point, named by no row. The protection of the recordings the start did
not find ends in the same step. When the rows cannot be read or removed, the protection stays, and
the next ``GetRosbag`` or ``ListRosbags`` call or the one-second timer tries again. A start that finds the storage available clears
the fault too. Clearing the fault by hand keeps the rows.

**A replaced disk.** A new disk has no marker, and a disk of another store has that store's marker,
so the storage stays unavailable and the rows of the old disk stay. To take the disk, create the
empty marker file the ERROR and the fault description name in ``storage_path``, for example
``touch <storage_path>/.ros2_medkit_rosbag_store.<id>``. The next ``GetRosbag`` or ``ListRosbags`` call,
or the next start, finds the storage available and removes the rows of the recordings that were on
the old disk.

While the storage is unavailable, the recordings it could not find are kept by every rule: the
startup reclassification, a clear, a heal, the cap (``max_bags`` and ``keep_first`` count only the
other recordings), the quota eviction, the age limits and the free-space floor skip them; in the
eviction order, ``keep_first`` ranks the first of the other recordings. ``max_total_storage_mb``
leaves them out, as they are not on the filesystem the new recordings are written to: the quota
eviction, the check before a new recording, ``over_quota: drop`` and the degraded mode count only the
other recordings. Once the storage is found again, the next stored recording enforces the quota on
every recording. While the startup check waits for the storage, every recording still counts.
Recording goes on: a new recording is
written to the storage path as it is, listed and served, and managed by the rules as usual. The floor
then measures the filesystem the new recordings are written to, not the disk that is not mounted.
A new recording never ends the unavailable state, also not at the next start: it does not carry the
marker. A directory that no row names is not removed. With no rows the storage counts as available,
so a disk that is not mounted while no recording is stored is not detected.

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

.. _rosbag-retention-rules:

Rosbag Retention Rules
~~~~~~~~~~~~~~~~~~~~~~

The parameters under ``snapshots.rosbag.retention.`` set a rule per fault: a ``priority``, an
``over_quota`` choice, a ``max_bags`` cap, ``keep_first``, what happens to the fault's recordings
when it heals (``on_healed``) or is cleared (``on_cleared``), how long they are kept in each status
(``max_age_sec``), and how much free space stays on the disk (``min_free_disk_mb``). They are read at
startup, validated and logged, and each one given at startup can be changed while the node runs (see
Changes While the Node Runs below). They are used only while
rosbag capture is on (``snapshots.rosbag.enabled: true``); with it off, the fault manager warns once
and ignores them. Without any ``snapshots.rosbag.retention.*`` parameter the fault manager behaves as
before. An example file is ``config/rosbag_retention.example.yaml``.

.. code-block:: yaml

   fault_manager:
     ros__parameters:
       snapshots:
         rosbag:
           retention:
             min_free_disk_mb: 1024
             sweep_interval_sec: 60
             defaults:
               priority: 10
               max_age_sec:
                 healed: 604800
                 cleared: 86400
             severity:
               INFO:
                 on_healed: delete
               ERROR:
                 priority: 50
             fault_codes:
               MOTOR-STALL:
                 priority: 900
                 max_bags: 5
                 keep_first: true
             patterns:
               gnss_fix:
                 match: 'GNSS\.FIX_LOST'
                 priority: 300
                 on_cleared: delete
             pattern_order: [gnss_fix]

Grammar, relative to ``snapshots.rosbag.retention.``:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Key
     - Meaning
   * - ``defaults.<field>``
     - Rule of every fault the other levels do not set.
   * - ``severity.<INFO|WARN|ERROR|CRITICAL>.<field>``
     - Rule of the faults with that severity.
   * - ``fault_codes.<CODE>.<field>``
     - Rule of one fault code. ``<CODE>`` has no ``.``; hyphens are allowed.
   * - ``patterns.<LABEL>.match``
     - ECMAScript regular expression that must cover the whole fault code.
   * - ``patterns.<LABEL>.<field>``
     - Rule of the faults the pattern matches.
   * - ``pattern_order``
     - List of every pattern label, in the order they are tried. With no patterns, leave the key out.
   * - ``<level>.max_age_sec.<active|healed|cleared>``
     - The ``max_age_sec`` field at any of the four levels above, one key per status.
   * - ``min_free_disk_mb``
     - Free space in MiB that must stay on the filesystem of ``storage_path``, integer ``0`` or more,
       default ``0`` (off). Below it, recordings are deleted in eviction order.
   * - ``sweep_interval_sec``
     - Seconds between two runs of the periodic job (the age sweep and the free-space floor), integer
       1-86400, default ``60``. The job runs only when a level sets a ``max_age_sec`` key above ``0``
       or ``min_free_disk_mb`` is above ``0``.

Fields:

.. list-table::
   :header-rows: 1
   :widths: 20 20 60

   * - Field
     - Values
     - Meaning
   * - ``priority``
     - integer 0-1000, default ``0``
     - Rank of the fault's recordings and of its captures waiting in the capture queue.
   * - ``over_quota``
     - ``keep`` (default) or ``drop``
     - What happens to a new recording that cannot fit the storage quota.
   * - ``max_bags``
     - integer ``0`` or more, default ``rosbag.max_bags_per_fault``
     - Recordings kept per fault record (per fault code and source for a ``per_source`` code). ``0``
       means no cap, only the quota applies.
   * - ``keep_first``
     - ``true`` or ``false`` (default)
     - With a ``max_bags`` of 2 or more, keep the first recording plus the ``max_bags - 1`` newest.
       Ignored with a warning when ``max_bags`` is below 2.
   * - ``on_healed``
     - ``keep`` (default) or ``delete``
     - What happens to the fault's recordings when it becomes HEALED. HEALED needs
       ``healing_enabled: true`` (default ``false``).
   * - ``on_cleared``
     - ``keep`` or ``delete``; default ``delete`` when ``rosbag.auto_cleanup`` is true and the fault's
       ``max_bags`` is 1, else ``keep``
     - What happens to the fault's recordings when it becomes CLEARED.
   * - ``max_age_sec``
     - keys ``active``, ``healed``, ``cleared``; each an integer ``0`` or more in seconds, default
       ``0`` (no limit)
     - Delete the fault's recordings when the fault is in that status and its last FAILED report is
       older than the limit. ``active`` means PREFAILED, PREPASSED or CONFIRMED: a fault reported
       once and never again ages out while it is still CONFIRMED.

**The cap per fault record.** When a recording is stored, each of its fault records keeps at most its
rule's ``max_bags`` recordings, resolved with the fault's severity as it is stored now. The rule is
chosen by fault code, the count is per record, so a ``per_source`` code with N records keeps up to N
times ``max_bags``. Over the cap the oldest recording of the record is removed. With ``keep_first``
and a ``max_bags`` of 2 or more the first recording is never removed by the cap: the record keeps it
plus the ``max_bags - 1`` newest, and the second oldest goes. "First" is the oldest recording of the
fault record still stored: once the quota has removed it, the next oldest is first. ``keep_first`` with a ``max_bags`` of 0 or 1 is ignored, and each
store of that fault code logs a warning. A fault that cannot be read when a recording is stored keeps
all its recordings in that store, with a warning; the next store decides again. A fault that is
reported again at a higher severity takes the cap of the higher severity.

**The clear.** A clear deletes the fault's recordings when its rule says ``on_cleared: delete``, and
keeps them with ``on_cleared: keep``, whatever ``rosbag.auto_cleanup`` and the cap are. Without
``on_cleared`` the default applies: with ``rosbag.auto_cleanup: true`` a clear deletes the fault's
recordings only when its ``max_bags`` is 1. ``max_bags: 3`` on a rule keeps the history of that fault
also when ``max_bags_per_fault`` is 1, and ``max_bags: 1`` deletes it also when ``max_bags_per_fault``
is 3.

**The heal.** A fault that becomes HEALED loses its recordings when its rule says
``on_healed: delete``. That holds for every status the fault heals from, PREFAILED included, and also
removes the recordings of earlier episodes of the code. Such a heal ends the fault's
``snapshots.recapture_cooldown_sec`` as a clear does, so a fault that confirms again inside the cooldown
is recorded again. Without ``on_healed`` the recordings and the cooldown stay.

Both actions run at the status change, resolved with the fault's severity at that moment, as the
write read it in its own transaction: the decision makes no further storage call. A report or clear
whose transaction loses the storage before it commits, its read included, commits nothing and waits
to be written again with the other refused writes; the action runs at its commit. A recording
shared by a burst loses only the link of the fault that healed or was cleared; the directory is
removed with the last link. Each removed recording is logged as
``Recording removed: <id> (fault healed)`` or ``(fault cleared)``, after its directory is gone.

**A recording made before a delete action never survives it.** Each fault code joins a recording when
the recording opens or when the fault confirms inside its post-fault window. A fault that heals or is
cleared with delete inside the window gets no row in that recording, unless it confirms again inside
the same window; a recording no fault keeps a row in is discarded when it is stored. A recording that
is closed but not stored yet when its fault heals or is cleared with delete is not stored for that
fault, also when the fault fails again before the store. A fault that joins after the delete action
keeps its row, unless it is still HEALED or CLEARED with delete when the recording is stored: a
confirmation whose capture runs only after the fault healed or was cleared with delete stores no row.
If the removal itself fails, also when the storage connection is lost right after the write
committed (logged as a warning, ``Heal cleanup ... failed`` or ``Auto-cleanup ... failed``), the
stored recordings stay until a space limit, the age limit or a later heal or deleting clear of the
fault removes them. Nothing retries the removal.

**Startup reclassification.** A fault that is HEALED at startup while healing is now disabled for its
code becomes CLEARED. Its recordings are deleted only when its rule says ``on_cleared: delete``
explicitly; the default of ``on_cleared`` does not apply there. A restart with healing turned off thus
deletes nothing that no rule asks to delete.

**The age.** ``max_age_sec`` counts from the fault's last FAILED report (``last_occurred``). A new
FAILED report starts the age again, in every status: a heal or a clear stores no new time, so a
fault that healed or was cleared long after its last FAILED report can lose its recordings at the
first pass after the change. A recording goes when its age in whole seconds is above the limit of
the fault's current status, resolved with the fault's current severity. Each ``max_age_sec`` key
resolves on its own across the four levels, and an explicit ``0`` at a more specific level wins for
that key: ``fault_codes.<CODE>.max_age_sec.active: 0`` keeps that code's recordings while
``defaults.max_age_sec.active`` is set. The age removes the link of the fault concerned, in any
status and regardless of ``keep_first``: a recording shared by a burst loses only that link, and the
directory goes with its last link. A link whose fault the storage no longer holds is not aged.

The periodic job runs on the retention worker every ``sweep_interval_sec``, only while a level sets a
``max_age_sec`` key above ``0`` or ``min_free_disk_mb`` is above ``0``; without either there is no
timer. The age sweep runs in it only while a ``max_age_sec`` key is above ``0``. The policy line at
startup ends with ``sweep: off`` or ``sweep: every <n> s``, then ``floor: off`` or
``floor: <n> MB``. Each age pass reads the rosbag rows and the faults once,
removes every expired link in one transaction, then removes the directories no row names any more
and logs ``Recording removed: <recording_id> (max_age_sec.active)`` (``.healed``, ``.cleared``) for
each. Each pass logs ``retention sweep: now=<ns> removed=<links>`` at DEBUG, ``now`` being the
wall-clock time the pass decided with. A storage failure logs one WARN
and the next pass tries again. A removal whose commit outcome is unknown logs one WARN and leaves
the directories; a committed removal then leaves a directory with no row. A FAILED report that
arrives while a pass runs, between its read and its delete, can lose the old recording the report
would have kept; the next confirmation records again. A recording stored after its fault's age
expired is removed by the next pass. While the configuration is invalid there is no age deletion.

The age uses the system clock and is not paused after a start or a clock jump. On a robot without a
battery-backed clock the fault manager must start after time synchronisation (with systemd:
``After=time-sync.target`` together with ``chrony-wait.service`` or
``systemd-time-wait-sync.service``), or recordings made before it can be deleted after it. A last
FAILED time in the future (a negative age) never deletes.

With ``audit_log.fail_closed: true``, a failed audit append stops the status actions that follow it:
a heal stops before its ``on_healed``, a startup reclassification before its ``on_cleared``, and a
symptom auto-cleared with its root cause stops its own ``on_cleared`` and that of the root cause. The
stored recordings stay until a space limit or a later status change removes them; a recording stored
after the failed append follows the fault's status like any store.

**What the rules do.** A new recording evicts only recordings whose priority is less than or equal to
its own, and evicts them in this order: lowest ``priority`` first, then the recordings whose faults are
all cleared, then healed, then active (any fault PREFAILED, PREPASSED or CONFIRMED); inside one
priority and status, a recording that ``keep_first`` protects goes after the others; then the oldest.
A recording is protected when it is the first recording of at least one of its fault codes whose rule
has ``keep_first`` with a ``max_bags`` of 2 or more. Priority and status still go before protection. A
recording shared by several faults (a burst) ranks by its highest-priority fault, with each fault's
severity as it is stored now, so a fault that was reported again at a higher severity moves its
recordings up. The ranking reads the links as they are after the new recording and the per-fault cap
are applied. The quota is enforced when a new recording is stored: if the per-fault cap removes every
new row (possible only when the new recording is older than the stored ones, after a backward clock
step), nothing is evicted in that store.

A new recording that does not fit after every allowed eviction follows ``over_quota`` of its
highest-priority fault (``keep`` when faults of equal priority disagree). ``keep`` stores it over the
quota and logs a warning; ``keep`` also deletes the recordings it was allowed to evict. ``drop`` drops
the new recording alone and deletes nothing. The log line of a drop names the path, the size, the
quota and the reason.

**The free-space floor.** With ``min_free_disk_mb`` above ``0`` the fault manager keeps that much
free space on the filesystem of the effective storage path: ``storage_path``, or the system temp
directory when it is empty. New recordings are written under it. A path not created yet is measured
on its nearest existing parent directory. The free space is what an unprivileged process may still
write (``statvfs`` ``f_bavail``). The floor never deletes a stored recording on another filesystem,
for example one written before ``storage_path`` moved to another disk with the database kept:
deleting it frees nothing the floor measures. The quota and ``max_age_sec`` still apply to it. The
floor also skips a recording whose directory, or the directory that holds it, the fault manager has
no write and search permission on (``access`` with ``W_OK | X_OK``): for example a directory another
user owns after a change of the fault manager's user, or a read-only filesystem. Its rows stay, and
it does not count as a recording the floor can delete. A recording whose directory does not exist
(``lstat`` fails with ``ENOENT`` or ``ENOTDIR``) frees nothing either: while the storage is available
a pass drops its rows without a measurement and goes on, and the open-time check below does not
count it as a recording it can delete. A directory ``lstat`` cannot read for another reason
(``EACCES`` on a parent that cannot be searched, ``ELOOP``, ``EIO``) may still exist: the floor
skips that recording and keeps its rows.

The floor is enforced by measuring, never by estimating. A pass measures the free space; while it is
below the floor, it deletes one whole recording in the eviction order above, removes its directory,
and measures again. It stops when the floor is met or nothing more can be deleted; the second case
logs one WARN that names the floor and the free space. That WARN comes once while the disk stays below
the floor; the next one follows a pass that met the floor. The size a recording is listed with is not
used: a file held open by a download, hard links and block rounding make it differ from what the
deletion frees. A removal after which the free blocks (``statvfs`` ``f_bfree``) are not above the
measurement before it also ends the pass, with one INFO line ``Rosbag free-space pass ended below
...: the measured free space did not go up after removing a recording``. That is the case on a
filesystem that frees space late (btrfs at its transaction commit, ZFS at its transaction group
sync), for a file held open by a download, and when another writer takes the space at once. The next
pass, after the next store or in the periodic job, carries on, so such a filesystem loses one
recording per pass and not every recording at once. On a filesystem where removing a recording frees
no space, keep the floor off (``min_free_disk_mb: 0``), for example when snapshots include
``storage_path`` or hard links point to its files: each pass removes a recording and gains nothing.
The free blocks count the root reserve: below
it ``f_bavail`` stays ``0`` after a removal, and the pass goes on while the free blocks go up. Each
removed recording is logged as ``Recording removed: <id> (min_free_disk_mb)``. Every pass ends with
one DEBUG line ``floor pass: removed=<n> free=<bytes> floor=<bytes> met=<true|false>
source=<filesystem|test-capacity>``. ``removed`` counts the recordings the pass deleted, the dropped
rows of a directory that does not exist included.

A pass runs at three moments, and one pass runs at a time, on the retention worker thread:

- after each store that kept the new recording, at its priority. A store whose per-fault cap removed
  every new row kept nothing and runs no pass. It never deletes a recording
  with a higher priority, and never one of the same priority created after the new recording: that
  one is left to its own pass, also when it was stored before this pass ran. A later recording of a
  lower priority can be deleted. The new recording goes only when
  nothing else of its priority or lower is left; then it is dropped and logged like a quota drop, with
  ``min_free_disk_mb`` as the reason. ``over_quota: keep`` does not keep a recording that leaves the
  free space below the floor, unless the pass ends before it: after a removal that failed or after
  which the free blocks did not go up, the new recording stays below the floor.
- in the periodic job, after the age sweep, with no priority limit: other data that fills the disk
  can then delete any recording, the highest priority last.
- once in the job of a change of ``min_free_disk_mb``, ``sweep_interval_sec`` or a max age while the
  node runs, also with no priority limit (see Changes While the Node Runs below).

The floor is a target, not a reservation: other writers can change the free space between two
measurements. When PostgreSQL shares the disk (``storage_type: postgres``), ``min_free_disk_mb`` is
also its headroom.

**Open-time floor check.** When a new recording is about to open (not when a fault joins the post-fault
window of an open one) and the free space is already below the floor, the recording starts only when
a recording of the fault's priority or lower on that filesystem can be deleted. Otherwise it is not
started: one INFO line names the floor, and the ring buffer stays for the next fault. The quota
estimate of the open-time check below is unchanged.

A failed read of the free space logs one WARN, and that pass or check skips the floor. A storage
failure during a pass logs one WARN and stops the pass with no directory removed; a removal whose
commit outcome is unknown logs one WARN, leaves the directory and stops the pass. Each of these ends the
pass with that one WARN. A removal that fails although the permission check passed (``EBUSY``, a
subdirectory without write permission inside the recording) logs ``Failed to remove recording
'<path>' (min_free_disk_mb): <error>`` and ends the pass. The rows of that recording are already
gone: its directory stays on disk with no row, unreachable and outside the quota, as on every removal
path, and the floor still measures its space. A pass loses at most one recording this way; when
every recording is blocked like that, each pass loses one more.

A configuration that sets only ``min_free_disk_mb`` (or only ``sweep_interval_sec``) is a configured
retention: quota eviction then follows the eviction order above, with every priority ``0``.
``min_free_disk_mb: 0`` keeps the floor off and is still a configured retention. While the
configuration is invalid, the floor is off.

**Test capacity (tests only).** When the environment variable
``ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE`` names a file when the fault manager starts, the free space
is not measured: it is the decimal capacity in that file, read again at each measurement, less the
sizes of the regular files under the storage path (symlinks not followed), and at least 0. In
place of the free blocks a pass compares the same value not floored at 0. A missing
or unreadable file is a failed measurement. The fault manager logs one WARN at startup, and each pass
line ends with ``source=test-capacity`` instead of ``source=filesystem``. It is not a parameter and
cannot be set over the API. Never set it on a robot.

**The capture queue.** A capture waits in the queue (``snapshots.capture_queue_depth``) until a capture
worker is free. Its priority is the ``priority`` of its fault's rule, resolved with the fault's severity
when a worker picks a capture and when a full queue drops one. The capture keeps the severity its fault
had when it confirmed, and a report that changes the stored severity changes it: a fault reported again,
while its capture waits, at a severity whose rule has a higher priority moves up (a priority need not
follow the severity). These decisions read no storage. A free worker runs the waiting capture with the
highest priority, the oldest first among equal priorities. The order is strict and has no aging: a
low-priority capture can wait as long as captures of a higher priority keep arriving. A full queue drops
the capture with the lowest priority, the new one included; among equal lowest priorities
``capture_queue_full_policy`` decides: ``reject_newest`` drops the newest (the new capture when it ties),
``drop_oldest`` the oldest. When the waiting captures keep changing while their priorities are read
(three reads in a row), a pick takes the capture with the highest priority of the last read among the
captures it read that still wait, and the oldest capture when none does; a drop uses arrival order and
``capture_queue_full_policy`` alone. Each logs a DEBUG line. Each dropped capture logs one WARN, not
throttled: ``Capture queue full (<policy>): dropped the [pending ]capture of '<code>' (priority <n>)``.
Without valid rules (none, or an invalid configuration) every priority is ``0``: the queue runs oldest
first and the policy alone decides the drop.

**The priority in the list.** ``~/list_rosbags`` and the gateway's ``GET .../bulk-data/rosbags``
show each recording's priority (``priorities``, ``x-medkit.priority``): the rank above, read when the
list is served. It is ``0`` without rules and while the configuration is invalid.

**Open-time check.** When a fault whose rule says ``over_quota: drop`` confirms, and the recording
is predicted not to fit, the recording is not started. The prediction is the stored bytes, less what the
per-fault cap frees for that fault (with that fault code's ``max_bags`` and ``keep_first``; the codes
that join the recording later are not known yet) and what the fault's priority allows to evict, plus
the bytes of recordings that are closed but not stored yet, plus the buffered bytes the recording
writes times ``1 + duration_after_sec / duration_sec``. With ``topics: entity`` and a resolved scope
those are the bytes of the faulting node's topics only, so a busy topic of another node does not refuse
the fault. The term for recordings not stored yet is an estimate of their payload (container and metadata overhead
are not included), counted only while no stored row names them; the store still decides with the
measured size. A refused fault logs one INFO line and leaves
the ring buffer in place for the next fault. The prediction is an estimate: a recording that grows past
it in its post-fault window is dropped when it is stored.

**Invalid configuration.** While the retention configuration is invalid, the quota is a hard stop for
new recordings: a recording that does not fit is dropped, and nothing is evicted for the quota. The
open-time check runs for every fault. No per-fault cap is applied and a cleared fault's recordings are
not removed (``auto_cleanup`` does nothing), because a cap taken from the defaults could remove a
history that a rule would keep. A heal keeps the recordings (``on_healed`` is ``keep``). Nothing is deleted by age,
and the free-space floor is off.

A failed attempt to open a recording keeps the ring buffer, so the next fault within ``duration_sec``
still gets its history.

**Resolution.** Each field of a fault's rule comes from the first level that sets it: its
``fault_codes.<CODE>`` entry, then the first label of ``pattern_order`` whose ``match`` covers the
whole fault code (only that pattern is used, even when a later one matches too), then
``severity.<SEVERITY>`` of the fault's current severity, then ``defaults``, then the built-in value. An
explicit value at a higher level wins also when it equals the built-in value: ``priority: 0`` on a
fault code beats ``priority: 50`` on its severity.

**Dotted fault codes.** A fault code with a ``.`` is configured through a pattern whose ``match``
escapes the dot (``GNSS\.FIX_LOST``), not as a ``fault_codes`` key.

**Keys the loader moves.** The ROS YAML loader mishandles some files. It moves the keys that follow an
empty mapping, and the keys that follow a dotted key that holds a mapping inside another mapping. So
``defaults`` becomes ``fault_codes.defaults``, or ``enabled`` lands under ``retention``. The loaded parameters cannot show this. At startup the fault
manager reads each parameters file that ROS applied to the process or to the node a second time with
its own YAML reader, which names the parameters of every node section the way a correct loader does
(nested node keys joined with ``/``, a key that holds ``ros__parameters`` and child node keys giving
both sections, nested keys below ``ros__parameters`` joined with ``.``, a dotted key as a namespace, an
empty mapping as nothing). The sections that apply to the node are the ones ``rclcpp`` applies to its
full name. In each of them the fault manager compares the names the loader produced with the names the file
says, as sets. The loader merges every genuine repeat (a name in two documents, a name under two
spellings), so a name it produced twice was moved onto an existing name and counts as a difference too. Any difference stops the fault manager with exit code 1; the message
names the file, the differing parameters and the key as written that probably caused it, with its line.
A file the fault manager cannot read is reported with a warning and skipped.

**Errors.** The fault manager reports every error it finds:

- a value of the wrong type (``priority: 5.0`` is a double, not an integer, ``max_bags: "3"`` is a
  string, ``keep_first: "yes"`` is a string, not a boolean), ``priority`` outside 0-1000, ``max_bags``
  below 0, ``over_quota`` other than ``keep`` or ``drop``, ``on_healed`` or ``on_cleared`` other than
  ``keep`` or ``delete`` (``on_cleared: 1`` is an integer), a ``max_age_sec`` value below 0 or not an
  integer, ``sweep_interval_sec`` outside 1-86400 or not an integer, ``min_free_disk_mb`` below 0 or
  not an integer;
- ``max_age_sec`` with a value instead of its keys (``max_age_sec: 5``), or with a key other than
  ``active``, ``healed`` and ``cleared``;
- an unknown severity name, an unknown field or an unknown key under the prefix;
- ``match`` outside ``patterns``, a pattern without ``match``, a ``match`` that is not a valid regular expression;
- a pattern missing from ``pattern_order``, a label in ``pattern_order`` that names no pattern, or twice.

A key with more segments than the grammar allows (``fault_codes.A.B.priority``), from a parameters
file or from ``-p``, stops the fault manager with exit code 1 too, also with rosbag capture off. Only
``max_age_sec`` takes one more segment, for its status: ``fault_codes.A.B.max_age_sec.active`` (a
dotted code) and ``fault_codes.A.B.max_age_sec`` are such keys. An
empty list (``pattern_order: []``, leave the key out) fails while the node is built: the fault manager
logs "Fault manager did not start" and exits with code 1. An empty key segment (``fault_codes..priority``
through ``-p``, or an empty YAML key) aborts inside ROS initialisation, before the fault manager runs.

Any other error does not stop the fault manager. It keeps running, does not use the rules (the quota
is then a hard stop for new recordings, see above) and reports the fault ``ROSBAG_RETENTION_CONFIG_INVALID`` (severity ``CRITICAL``, source the
fault manager node, description the errors). That fault starts no capture. Clearing it does not fix
the configuration: the next fault that confirms after the clear reports it again. A confirmation
committed before the clear does not, also when it is announced after it, and also when the clear
itself is announced late, after a PostgreSQL commit of unknown outcome. A start with a valid configuration
(or none) clears it. The report and the clear of the fault go through the report queue as a
``ReportFault`` and a ``ClearFault`` call do: while the storage cannot write (for example a SQLite file
another process holds locked, or a PostgreSQL server that cannot be reached at start) they wait there,
and the node still starts. A report that the queue does not take because it is full, a report the
storage refuses and a clear not applied within ``clear_timeout_sec`` are logged and tried again every
second. A report of the fault that enters the queue while a clear of the fault waits there or is
being written is written after the clear, so the fault is ``CONFIRMED`` again.

At startup the fault manager also warns once, listing every parameter override that no declaration
consumed, so a misspelled key does not pass unnoticed.

**Changes While the Node Runs.** Each retention parameter given at startup can be changed while the
fault manager runs, for example through the gateway:

.. code-block:: bash

   curl -X PUT \
     http://localhost:8080/api/v1/apps/fault_manager/configurations/snapshots.rosbag.retention.fault_codes.MOTOR_OVERHEAT.priority \
     -H 'Content-Type: application/json' -d '{"data": 900}'

- Only the parameters given at startup exist. ``min_free_disk_mb`` (``0``) and ``sweep_interval_sec``
  (``60``) always exist, so they can be changed also when not given; that declaration alone does not
  configure the retention, the rules follow the parameters given at startup or changed since. A first
  change on a fault manager started without retention parameters makes the retention configured
  (every priority ``0``). Adding or removing a rule needs a restart: a key not given at startup answers
  HTTP 400 with ``parameter '<name>' cannot be set because it was not declared``.
- A change is validated as the whole configuration with the change applied, by the same parser as at
  startup. It is refused when it adds an error the current configuration does not have: HTTP 400, the
  reason names each new error with its full parameter name, and nothing changes. A retention parameter
  cannot be unset: a ``PARAMETER_NOT_SET`` value is refused, and the gateway answers a JSON ``null``
  with HTTP 400 before it sends anything. A set that holds retention
  parameters and other parameters at once (``set_parameters_atomically``) is refused: set the retention
  parameters on their own. The gateway sets one parameter per request.
- An accepted change of a valid configuration becomes the rules at once and logs one INFO line
  ``Rosbag retention rules changed (configured): <rules>``. A job on the retention worker then applies
  it to the stored recordings and ends with one INFO line ``Rosbag retention change applied: ...``:

  - ``priority`` and ``over_quota``: the next decision and the next listing use them; nothing is
    removed, and no age or floor pass runs.
  - A lower ``max_bags`` for a fault code with stored recordings, also when a changed ``match`` or
    ``pattern_order`` moves the code to another rule: the cap applies to its recordings at once, each
    removal logged as ``Recording removed: <recording_id> (its max_bags)``.
  - ``on_cleared`` or ``on_healed`` becoming ``delete`` (also through the clear default): the
    recordings of faults already CLEARED or HEALED go, logged with ``(fault cleared)`` or
    ``(fault healed)``, and the ``snapshots.recapture_cooldown_sec`` of each such fault ends, as at
    the status change. A fault that failed again before the job reached it keeps them.
  - ``max_age_sec``, ``min_free_disk_mb`` and ``sweep_interval_sec``, and a ``match`` or
    ``pattern_order`` change when a pattern sets a max age: the periodic job takes the new interval (its
    next pass one interval after the change), and the age pass (when a max age is set) and the floor
    pass (when the floor is above 0) run at once. With no max age and the floor at 0 the periodic job is
    off and no pass runs. Only these changes run a pass. A floor pass that already runs reads
    ``min_free_disk_mb`` again at each step: from its next step it stops at the new floor, at once
    for ``0``. The INFO line ends with
    ``passes run: <age sweep, floor pass, or none>; periodic job <every <n> s, off, or unchanged>``.

- A failure in the job logs WARN lines: a failing age or floor pass logs its own WARN, as in the
  periodic job, and the change then logs one summary WARN. A floor pass fails on a storage failure
  or a failed measurement; a directory it could not remove, and a measurement that did not rise, end
  it without a failure. The summary WARN reads ``Rosbag retention change not applied:
  <caps, status actions, sweep, floor> failed: <error>``, the error of a failed storage read for the
  caps and the status actions. The PostgreSQL storage logs its reconnection attempts under its own
  logger, ``postgres_fault_storage``. The parameter keeps its new value. A job compares the rules with
  the rules it last applied in full; after a failure none count as applied. The next job, from a set
  of any retention parameter (the same value included), then applies every cap and every ``delete``
  status action of the rules to the stored recordings, and runs the age and floor passes when a max age
  is set or the floor is above 0.
- A job that runs while recordings are protected (an unavailable storage, or a startup check that
  waits for the storage) skips them. Once the protection ends, one job applies the rules as after a
  failure, so the skipped recordings get every cap and status action.
- In degrade each invalid value can be repaired on its own: a change that leaves only errors the
  configuration already had is accepted, the node stays degraded and logs
  ``Rosbag retention rules changed (degraded): ...``. The change that leaves no error ends degrade: the
  rules apply as above and ``ROSBAG_RETENTION_CONFIG_INVALID`` is cleared. Degrade applied no cap and
  no ``delete`` on clear, so that job applies every cap and every ``delete`` status action of the
  rules.
- With rosbag capture off a change is validated the same way and logs that the rules are not used.
- A change is lost at restart: the parameters file wins.

A refused change answers 400, not 403, also when the parameter name contains "read-only": the gateway
decides 403 from the parameter's descriptor (see :doc:`/api/rest`).

.. seealso::

   :doc:`/tutorials/snapshots` for detailed snapshot configuration examples.

Audit Log
---------

An append-only, hash-chained record of fault state transitions, for deployments
that have to show afterwards what the fault state was and when it changed. Off
by default: with it off there is no table, no file and no write cost.

The ``source`` of a row says what drove the transition. A report drives
``occurred`` and ``confirmed`` rows and its ``source_id`` is the source. An
automatic transition carries its mechanism: ``auto_confirm_timer``,
``auto_heal``, ``startup_reclassify``, ``clear_service`` (an operator clear) and
``correlation_auto_clear`` (a symptom cleared with its root cause). The
``owner`` of a row is the owner of a per-source record and is empty for the
shared record of a code, so a shared record's rows are unchanged and an existing
chain still verifies. A log created before the ``owner`` column existed gets the
column on open.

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
       ``confirmed_only``. Any other value falls back to ``all`` with a warning. Both modes
       also record ``rosbag_deleted``: one event per linked fault when a client deletes a
       recording (see :ref:`rest-rosbag-delete`), with the fault's status at the delete.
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
       processing. A heal, a startup reclassification, or a symptom auto-cleared
       with its root cause whose append fails does not run the rosbag status
       actions that follow it (``on_healed``, ``on_cleared``; for the symptom also
       the root cause's ``on_cleared``): the stored recordings stay until a space
       limit or a later status change removes them, and a recording stored after
       the failed append follows the fault's status like any store. A client
       delete of a recording whose ``rosbag_deleted`` events cannot be appended
       is refused (``503``) and deletes nothing.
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
