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

PostgreSQL Storage
~~~~~~~~~~~~~~~~~~

PostgreSQL support is off by default. To build it, install ``libpq-dev`` and configure the
package with ``-DPOSTGRES_SUPPORT=ON``. The build downloads libpqxx 7.10.7 from GitHub and links
it statically, so it needs network access at configure time. rosdep installs nothing for it.

.. code-block:: bash

   colcon build --packages-select ros2_medkit_fault_manager --cmake-args -DPOSTGRES_SUPPORT=ON

A build without the option stops at startup when ``storage_type`` is ``postgres``.

- Supported servers: PostgreSQL 14 and newer.
- One database belongs to exactly one fault manager. A record is keyed by ``(fault_code, owner)``,
  so two fault managers on one database merge their records and delete each other's rosbag rows.
  Give each fault manager its own database, or its own schema with
  ``options=-csearch_path=<schema>`` in the connection string.
- Tables written before records were keyed by owner (one row per fault code) are migrated in place
  on the first connection: ``owner`` is added to ``faults``, ``freeze_frames``, ``snapshots``,
  ``near_misses`` and ``rosbag_files``, the primary keys on the fault code are replaced by unique
  indexes that include it, and every existing row becomes the shared record of its code (owner
  ``*``), keeping its ``reporting_sources``. The same rules as for SQLite apply, see the package
  README. The migration runs in one transaction. It is one way: opening a migrated database with
  an earlier release is unsupported, and a copy taken before the upgrade is the only way back.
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
   * - The server accepts the connection, but the schema cannot be created (for example, the
       user has no ``CREATE`` privilege), or an existing table lacks a column the node uses
     - Does not start. The error is the message of the server.
   * - The server cannot be reached at startup: refused, timeout, unknown host, wrong password,
       missing database or role
     - Starts without storage and logs the reason. Requests try to connect, and the schema is
       created on the first connection that succeeds.
   * - The server goes away while the node runs
     - Keeps running. A request that waits for the server fails after ``tcp_user_timeout``, then
       requests try to reconnect.

A wrong password or a missing database counts as unreachable. libpq reports these only as text,
and some of them pass on their own, for example a database that a container creates while it
starts. Values that libpq checks only when it connects, such as ``sslmode=required`` or
``port=abc``, also count as unreachable: the node runs without storage and logs libpq's reason on
every attempt. If the server can be reached only later and then refuses the schema, the node stops
at that point.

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

.. list-table::
   :header-rows: 1
   :widths: 25 15 60

   * - Parameter
     - Default
     - Description
   * - ``report_fault_queue_depth``
     - ``100``
     - Requests ``~/report_fault`` holds until the node reads them. The same depth applies to the
       answers that clients have not acknowledged yet. Read once at startup; setting it on a
       running node is refused. A value outside 1 to 65536 is clamped to the nearest end with a
       warning.

Past the depth the middleware drops requests without an answer. Size it for the requests that
can arrive at once: a FaultReporter has one request in flight per fault code, and the OPC UA plugin
sends up to 256 buffered reports at once when the fault manager becomes reachable.

- ``FaultReporter`` sends a dropped report again after ``ack_timeout_sec``.
- graph_watchdog and the gateway's fault triggers report again on their next tick while the
  condition holds.
- The OPC UA plugin reports once per alarm transition, so a dropped report is lost.

A deep queue that the node reads slowly also costs duplicates: a FaultReporter request that waits
longer than ``ack_timeout_sec`` is sent again while the first copy is still in the queue, and the
manager processes both. A repeated FAILED counts toward the debounce.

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
   code, source and reported severity until the node restarts, so a reporter that repeats the
   report at a high rate produces one line.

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
- The services that act on one record (``ClearFault``, ``GetFault``, ``GetSnapshots``,
  ``GetRosbag``) take a ``source_id``. It names the record it owns (``*`` for the shared one). When no
  record has that owner, it names the record that source reports into, so a client that knows only a
  reporting source still reaches the shared record of a default code. An empty ``source_id`` applies
  when exactly one record carries the code, and is refused as ``ambiguous:`` when several do.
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
       Per-source records of one code that confirm inside the cooldown share one capture of
       the code's topics: it is sampled once and every record lists it under its own owner.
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
     - Policy when the queue is full: ``reject_newest`` or ``drop_oldest``.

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
     - How many recordings one fault record keeps. Past the cap the oldest is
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

Every row records the stored severity of the fault record at the transition,
the value ``GET /faults`` and the fault events show. The severity a single
report carried is in the near-miss series and in the severity mismatch warning.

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
