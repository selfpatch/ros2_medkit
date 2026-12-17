Message Definitions
===================

This page documents the ROS 2 message and service interfaces provided by
``ros2_medkit_msgs``. These interfaces are used for fault reporting, querying,
and real-time event notifications.

.. contents:: Table of Contents
   :local:
   :depth: 2

Messages
--------

Fault.msg
~~~~~~~~~

Core fault data model representing one fault record.

A record is identified by the pair (``fault_code``, owner). A code listed with
``per_source: true`` in ``fault_thresholds.yaml`` has one record per reporting source, owned by
the ``source_id`` of the ``ReportFault`` call. Every other code has one record shared by all
its sources, owned by the reserved id ``*``. Each record has its own status, debounce counter,
``occurrence_count``, severity and timestamps, and is cleared on its own.

``owner`` names the record a ``Fault`` describes. Passed back as ``source_id``, it addresses exactly
that record, also when a stored shared record and a per-source record of one source carry the same
``reporting_sources`` after the code changed from shared to ``per_source``.

.. code-block:: text

   # Global fault identifier (e.g., "MOTOR_OVERHEAT", "SENSOR_FAILURE_001")
   string fault_code

   # Fault severity level (use SEVERITY_* constants)
   uint8 severity

   # Human-readable description of the fault condition
   string description

   # Timestamp when the current occurrence started (reset when a FAILED event
   # reactivates a CLEARED fault, so it moves with occurrence_count instead of
   # marking the fault's first report ever)
   builtin_interfaces/Time first_occurred

   # Timestamp when this fault last occurred (FAILED events only; a PASSED
   # event is the fault ending, not occurring, and does not touch this field)
   builtin_interfaces/Time last_occurred

   # Timestamp of the last PASSED event reported for this fault (zero = never)
   builtin_interfaces/Time last_passed

   # Number of times this fault has occurred, counted on edges: one for the first
   # FAILED event, and one more each time a FAILED event arrives while the fault is
   # CLEARED. Repeated FAILED events within one occurrence do not increment it;
   # last_occurred is what advances on those.
   uint32 occurrence_count

   # Current fault status (PREFAILED, PREPASSED, CONFIRMED, HEALED, CLEARED)
   string status

   # Every source that reported this record: one for a per-source record, all of
   # them for a shared one.
   string[] reporting_sources

   # Owner of the record this Fault describes: the reporting source of a
   # per-source record, "*" for a shared record.
   string owner

**Severity Constants:**

.. list-table::
   :header-rows: 1
   :widths: 25 10 65

   * - Constant
     - Value
     - Description
   * - ``SEVERITY_INFO``
     - 0
     - Informational message, no action required
   * - ``SEVERITY_WARN``
     - 1
     - Warning, may require attention
   * - ``SEVERITY_ERROR``
     - 2
     - Error, impacts functionality
   * - ``SEVERITY_CRITICAL``
     - 3
     - Critical error, requires immediate attention. Bypasses debounce.

**Status Constants:**

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - Status
     - Description
   * - ``PREFAILED``
     - Debounce counter < 0 but above threshold. Fault detected but not confirmed.
   * - ``PREPASSED``
     - Debounce counter > 0 but below threshold. Trending towards resolution.
   * - ``CONFIRMED``
     - Debounce counter <= confirmation threshold. Fault active and verified.
   * - ``HEALED``
     - Debounce counter >= healing threshold. Resolved by PASSED events.
   * - ``CLEARED``
     - Manually acknowledged via ClearFault service.

**Debounce Lifecycle:**

.. code-block:: text

   PREFAILED ←────────────────→ PREPASSED
       │      (counter crosses 0)    │
       ▼                             ▼
   CONFIRMED                      HEALED
       │                          (retained)
       ▼
   CLEARED (manual)

FaultEvent.msg
~~~~~~~~~~~~~~

Real-time fault event notifications published on ``/fault_manager/events`` by default.
When the fault manager runs under an additional namespace, the topic follows the same
prefix (for example ``/robot1/fault_manager/events``).

.. code-block:: text

   # Event type (fault_confirmed, fault_cleared, fault_updated)
   string event_type

   # The fault data (current state after the event)
   Fault fault

   # Time of the change this event reports. An event published late, after the storage
   # could not be read, carries the commit time of the change.
   builtin_interfaces/Time timestamp

   # Symptom codes auto-cleared with a root cause that was cleared or healed (correlation feature)
   string[] auto_cleared_codes

**Event Types:**

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Event
     - Description
   * - ``fault_confirmed``
     - Fault transitioned from PREFAILED to CONFIRMED
   * - ``fault_cleared``
     - Fault ended: cleared via the ClearFault service, or healed when PASSED
       events crossed the healing threshold (``fault.status`` distinguishes
       ``CLEARED`` from ``HEALED``)
   * - ``fault_updated``
     - Fault data changed without status transition (e.g., new occurrence)

MutedFaultInfo.msg
~~~~~~~~~~~~~~~~~~

One muted symptom record.

.. code-block:: text

   string fault_code            # The muted record's fault code
   string root_cause_code       # Root cause that mutes it now
   string root_cause_source_id  # Owner of that root cause record
   string rule_id               # Correlation rule ID that matched
   uint32 delay_ms              # Time delay from root cause [ms]
   string source_id             # Owner of the muted record

ClusterInfo.msg
~~~~~~~~~~~~~~~

Auto-detected fault cluster information.

.. code-block:: text

   string cluster_id              # Unique cluster ID
   string rule_id                 # Correlation rule ID
   string rule_name               # Human-readable rule name
   string label                   # Cluster label (e.g., "Communication Storm")
   string representative_code     # Primary fault code for display
   string representative_severity # Severity of representative fault
   string[] fault_codes           # Fault code of each member record
   uint32 count                   # Number of member records
   builtin_interfaces/Time first_at  # First fault timestamp
   builtin_interfaces/Time last_at   # Last fault timestamp
   string[] fault_owners          # Owner of each member record, same order
   string representative_owner    # Owner of the representative record

Services
--------

ReportFault.srv
~~~~~~~~~~~~~~~

Report a fault event to the FaultManager.

**Request:**

.. code-block:: text

   string fault_code   # Global fault identifier (UPPER_SNAKE_CASE)
   uint8 event_type    # EVENT_FAILED (0) or EVENT_PASSED (1)
   uint8 severity      # Fault.SEVERITY_* constant (for FAILED events)
   string description  # Human-readable description
   string source_id    # Fully qualified node name (e.g., "/powertrain/temp_sensor").
                       # Owns the record of a per_source code. "*" is reserved and refused.

**Response:**

.. code-block:: text

   bool accepted       # True if event was accepted

**Example Usage:**

.. code-block:: cpp

   #include "ros2_medkit_msgs/srv/report_fault.hpp"

   auto request = std::make_shared<ros2_medkit_msgs::srv::ReportFault::Request>();
   request->fault_code = "MOTOR_OVERHEAT";
   request->event_type = ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED;
   request->severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
   request->description = "Motor temperature exceeded 85°C";
   request->source_id = get_fully_qualified_name();

   auto result = client->async_send_request(request);

ClearFault.srv
~~~~~~~~~~~~~~

Clear/acknowledge one fault record.

**Request:**

.. code-block:: text

   string fault_code                # Fault code to clear
   bool   skip_correlation_auto_clear  # Opt out of correlation cascade clear
   string source_id                 # Owner of the record, or a source that reports into it

**Response:**

.. code-block:: text

   bool success            # True if the record was found and cleared
   string message          # Status message or error description
   string[] auto_cleared_codes  # Symptoms auto-cleared with root cause

``source_id`` names the owner of the record to clear (``*`` for a shared record). When no
record has that owner, it names the record that source reports into. Leaving it empty is
unscoped: the call applies to the one record of the ``fault_code`` that is not ``CLEARED``. With
several active records, a code configured shared means its shared record; any other code fails
with ``success=false`` and a ``message`` beginning ``ambiguous:`` that lists the owners. With no
active record, a shared code means its shared record and a code with one record means that one.
An ambiguous call clears nothing. ``GetFault``, ``GetSnapshots`` and ``GetRosbag`` carry
the same field and resolve the same way. On ``GetRosbag`` it scopes the ``fault_code``
lookup only, and the ``recording_id`` path ignores it.

``GetRosbag`` answers with ``fault_codes`` and ``fault_owners``, parallel arrays with one entry per
fault record the recording is attached to. A burst of several per-source records of one code
lists the code once per owner. A shared record is one entry carrying the owner ``*``.

When ``skip_correlation_auto_clear`` is ``false`` (default), clearing a
root-cause fault also clears every symptom that the correlation engine
attributes to it via ``auto_clear_with_root`` rules; the cleared
symptom codes are returned in ``auto_cleared_codes``. When ``true``,
only the requested record is cleared and ``auto_cleared_codes`` is
empty. Either way the cleared root cause ends its relations: the symptoms it
muted are unmuted, and it no longer mutes later reports. The gateway's per-entity ``DELETE
/{entity-path}/faults/{fault_code}`` route sets this to ``true`` so
that an operator with access to one entity cannot cascade-clear
correlated symptoms reported by apps in other entities, and its
per-entity ``DELETE /{entity-path}/faults`` does the same for every
record it clears. The global ``DELETE /api/v1/faults`` route leaves it
``false`` so cluster-wide clearing still works. There is no
``DELETE /api/v1/faults/{fault_code}`` route: a bare fault code is not
an address, because a ``per_source`` code names as many records as there
are sources reporting it. A client that wants the cascade for one record calls
``ClearFault`` directly with that record's ``fault_code`` and
``source_id``.

.. note::

   ``skip_correlation_auto_clear`` was added in ``ros2_medkit_msgs`` post-0.4.0,
   and ``source_id`` after it. ``source_id`` was also added to ``GetFault``,
   ``GetSnapshots`` and ``GetRosbag`` (request), ``fault_owners`` to ``GetRosbag``
   (response), ``owner`` to ``Fault``, ``source_id`` to ``MutedFaultInfo``, and
   ``fault_owners`` and ``representative_owner`` to ``ClusterInfo``. Adding a
   field changes the type hash. Ten interfaces change: ``Fault``, ``FaultEvent``,
   ``ListFaults`` and ``ListFaultsForEntity`` (they contain ``Fault``),
   ``MutedFaultInfo`` and ``ClusterInfo``, and ``ClearFault``, ``GetFault``,
   ``GetSnapshots`` and ``GetRosbag``. ``ReportFault`` keeps its
   hash, so reporters that were not rebuilt keep working. Every other client of
   the fault manager must be rebuilt against this ``ros2_medkit_msgs``, including
   out-of-tree callers that use ``ros2 service call`` or a generated client.
   A peer that was not rebuilt gets no error: on Jazzy with Fast DDS it gets no
   fault events and its ``ListFaults``, ``GetFault`` and ``ClearFault`` calls
   never answer, and with Cyclone DDS ``ListFaults`` returns wrong entries.

ListFaults.srv
~~~~~~~~~~~~~~

Query faults from the FaultManager with optional filtering.

**Request:**

.. code-block:: text

   bool filter_by_severity   # Whether to filter by severity
   uint8 severity            # Severity to filter by (if filter_by_severity=true)
   string[] statuses         # Status filter (empty = CONFIRMED only)
   bool include_muted        # Include correlated symptoms
   bool include_clusters     # Include cluster information

**Response:**

.. code-block:: text

   Fault[] faults             # Matching faults
   uint32 muted_count         # Total muted faults
   MutedFaultInfo[] muted_faults  # Muted fault details (if requested)
   uint32 cluster_count       # Total clusters
   ClusterInfo[] clusters     # Cluster details (if requested)

**Example: Query all confirmed and pre-failed faults:**

.. code-block:: cpp

   auto request = std::make_shared<ros2_medkit_msgs::srv::ListFaults::Request>();
   request->filter_by_severity = false;
   request->statuses = {"CONFIRMED", "PREFAILED"};

   auto result = client->async_send_request(request);

Checked fault reads
~~~~~~~~~~~~~~~~~~~

Use ``/fault_manager/list_faults_checked`` (``ListFaultsChecked``) for the same
filters and correlation fields as ``ListFaults`` plus ``success`` and
``error_message``. Only a successful empty result means no faults matched.

``/fault_manager/get_fault_checked`` (``GetFaultChecked``) accepts the same
``fault_code`` and ``source_id`` as ``GetFault``. Use the owner to select a
specific record. A missing, rejected or ambiguous request returns
``success=false`` and ``storage_unavailable=false``. A storage failure sets
``storage_unavailable=true`` and returns no partial record. The gateway checks
scope against the list before requesting the selected record's environment.
If only the environment read fails, the owner sees 503 and callers outside
the reporting scope still see 404.
Neither checked service returns driver details on failure.

The original services keep their names and message definitions. A legacy
``ListFaults`` client still gets an empty list on a failed read. Upgrade the
fault manager before the gateway. The gateway requires the checked services
and returns HTTP 503 when they are missing.

.. warning::

   Deploy the gateway and its updated fault provider plugins together. Replace
   the OPC UA shared library with the build from the same release. For custom
   providers that project manager records, adopt ``ManagerBackedFaultProvider``,
   propagate errors from ``list_entity_faults`` and rebuild against the new
   headers. Plugin API version 9 alone does not identify this behavior.
   An older library can still load, hide a failed read behind an empty list
   or forward a clear when the ownership check failed.

   Before enabling traffic, verify in staging that a failed storage read
   returns HTTP 503 on the plugin entity's fault list and that deleting a
   fault in that state sends no clear request to the manager.

GetFaultManagerStatus.srv
~~~~~~~~~~~~~~~~~~~~~~~~~

Call ``/fault_manager/get_status`` with an empty request. A point lookup
tests the fault table, including an empty one, and follows the normal
PostgreSQL reconnect backoff. PostgreSQL statements in the probe transaction
have a 150 ms timeout so an exclusive table lock cannot indefinitely block
the manager. Connection attempts use the existing connection timeout.
The result includes

- ``storage_type`` (``memory``, ``sqlite`` or ``postgres``) and ``connected``
  (whether this read succeeded).
- ``last_error`` (empty, ``read_failed`` or ``connection_failed``) for checked
  reads, probes and skipped startup work. ``last_connection_error`` describes
  the last failed PostgreSQL connection round using a fixed category such
  as ``connection_refused``. Unknown messages use ``connection_failed``.
  Both fields retain history after recovery.
- ``near_miss_trim_skipped``, ``healed_reclassification_skipped`` and
  ``identity_check_skipped`` record which startup operations storage refused.
  The last flag covers the check for records whose stored owner conflicts
  with the configured identity mode. These flags survive recovery.

GetSnapshots.srv
~~~~~~~~~~~~~~~~

Retrieve diagnostic snapshots captured at fault occurrence time.

See :doc:`/tutorials/snapshots` for detailed usage.

MedkitDiscoveryHint.msg
~~~~~~~~~~~~~~~~~~~~~~~

Push-based entity enrichment hints published by ROS 2 nodes to the gateway
via the ``/ros2_medkit/discovery`` topic. The topic beacon plugin
(``ros2_medkit_topic_beacon``) subscribes to this topic and enriches the
discovery merge pipeline with the received metadata.

.. code-block:: text

   # Required
   string entity_id                        # Target entity (App or Component ID)

   # Identity hints
   string stable_id                        # Stable ID alias (x-medkit-stable-id metadata)
   string display_name                     # Human-friendly display name

   # Topology hints
   string[] function_ids                   # Function membership (entity belongs to these Functions)
   string[] depends_on                     # IDs of entities this entity depends on
   string component_id                     # Parent Component binding

   # Transport hints
   string transport_type                   # "nitros_zero_copy", "shared_memory", "intra_process"
   string negotiated_format               # "nitros_image_bgr8", etc.

   # Process diagnostics
   uint32 process_id                       # OS process ID (PID), 0 = not provided
   string process_name                     # Process name (e.g. "component_container")
   string hostname                         # Host identifier (for distributed systems)

   # Freeform metadata
   diagnostic_msgs/KeyValue[] metadata    # Arbitrary key-value pairs

   # Timing
   builtin_interfaces/Time stamp           # Timestamp for TTL calculation

All fields except ``entity_id`` are optional. Empty strings and empty arrays
mean "not provided" and are ignored by the plugin.

The same field semantics apply to ``ParameterBeaconPlugin`` via node
parameters. See :doc:`/config/discovery-options` for parameter naming.

The ``stamp`` field is used by the beacon TTL lifecycle:

- **ACTIVE** - hint is within the configured TTL (enrichment applied)
- **STALE** - hint is past TTL but within expiry (diagnostic data preserved,
  enrichment still applied with stale flag)
- **EXPIRED** - hint is past expiry (removed from enrichment)

**Example publisher (C++):**

.. code-block:: cpp

   #include "ros2_medkit_msgs/msg/medkit_discovery_hint.hpp"

   auto pub = node->create_publisher<ros2_medkit_msgs::msg::MedkitDiscoveryHint>(
     "/ros2_medkit/discovery", 10);

   ros2_medkit_msgs::msg::MedkitDiscoveryHint hint;
   hint.entity_id = "my_sensor_node";
   hint.display_name = "Temperature Sensor";
   hint.function_ids = {"thermal_monitoring"};
   hint.process_id = getpid();
   hint.stamp = node->now();
   pub->publish(hint);

See Also
--------

- :doc:`/design/ros2_medkit_fault_reporter/index` - How to report faults from your nodes
- :doc:`/tutorials/fault-correlation` - Configure fault correlation rules
- :doc:`/tutorials/snapshots` - Diagnostic snapshot capture
- :doc:`/design/ros2_medkit_fault_manager/index` - FaultManager design documentation
- :doc:`/tutorials/plugin-system` - Beacon plugin configuration and development
