Configuring Fault Correlation
=============================

This tutorial shows how to configure fault correlation to automatically
identify root causes and reduce fault noise in complex systems.

.. contents:: Table of Contents
   :local:
   :depth: 2

Overview
--------

When multiple faults occur in rapid succession, they often share a common
root cause. Fault correlation helps by:

- **Hierarchical mode**: Identifying root cause → symptom relationships.
  Symptoms are muted while the root cause is displayed.
- **Auto-cluster mode**: Grouping similar faults that occur within a time
  window into a single cluster.

This is similar to:

- **AUTOSAR DEM event combination** - grouping related diagnostic events
- **AIOps alert correlation** - reducing alert storms in monitoring systems

Benefits:

- Reduced fault noise for operators
- Faster root cause identification
- Cleaner fault lists in dashboards

How It Works
~~~~~~~~~~~~

**Hierarchical Mode Flow:**

.. uml::

   @startuml
   skinparam backgroundColor #FEFEFE
   skinparam sequenceMessageAlign center

   participant "Fault Source" as src
   participant "FaultManager" as fm
   participant "CorrelationEngine" as ce
   database "Fault Storage" as db

   == Root Cause Detected ==
   src -> fm: ReportFault(ESTOP_001, CRITICAL)
   fm -> ce: process_fault("ESTOP_001")
   ce -> ce: Register as root cause\n(rule: estop_cascade, window: 2000ms)
   ce --> fm: is_root_cause=true
   fm -> db: Store fault
   fm --> src: accepted

   == Symptoms Arrive (within window) ==
   src -> fm: ReportFault(MOTOR_COMM_FL, ERROR)
   fm -> ce: process_fault("MOTOR_COMM_FL")
   ce -> ce: Matches MOTOR_* pattern\nWithin 2000ms window
   ce --> fm: should_mute=true, root_cause="ESTOP_001"
   fm -> db: Store fault (muted)
   note right: Fault stored but\nnot published to SSE

   src -> fm: ReportFault(DRIVE_FAULT, ERROR)
   fm -> ce: process_fault("DRIVE_FAULT")
   ce --> fm: should_mute=true
   fm -> db: Store fault (muted)

   == Query Faults ==
   src -> fm: ListFaults()
   fm --> src: [ESTOP_001], muted_count=2

   == Clear Root Cause ==
   src -> fm: ClearFault(ESTOP_001)
   fm -> ce: process_clear("ESTOP_001")
   ce --> fm: auto_cleared=[MOTOR_COMM_FL, DRIVE_FAULT]
   fm -> db: Clear all 3 faults
   @enduml

**Auto-Cluster Mode Flow:**

.. uml::

   @startuml
   skinparam backgroundColor #FEFEFE

   participant "Fault Source" as src
   participant "FaultManager" as fm
   participant "CorrelationEngine" as ce

   note over ce: min_count=3, window=500ms\nrepresentative=highest_severity

   == Faults Accumulate ==
   src -> fm: ReportFault(SENSOR_001, ERROR)
   fm -> ce: process_fault("SENSOR_001", "ERROR")
   ce -> ce: Start pending cluster\n[SENSOR_001]
   ce --> fm: cluster_id="sensor_storm_1"
   note right: Not yet active\n(count=1 < min_count=3)

   src -> fm: ReportFault(SENSOR_002, WARN)
   fm -> ce: process_fault("SENSOR_002", "WARN")
   ce -> ce: Add to pending\n[SENSOR_001, SENSOR_002]
   ce --> fm: cluster_id="sensor_storm_1"

   == Cluster Activates ==
   src -> fm: ReportFault(SENSOR_003, CRITICAL)
   fm -> ce: process_fault("SENSOR_003", "CRITICAL")
   ce -> ce: count=3 >= min_count\n**CLUSTER ACTIVE**
   ce -> ce: Select representative:\nSENSOR_003 (highest severity)
   ce --> fm: should_mute=false (is representative)\nretroactive_mute=[SENSOR_001, SENSOR_002]
   note right #LightGreen: SENSOR_003 shown\nothers muted

   src -> fm: ReportFault(SENSOR_004, ERROR)
   fm -> ce: process_fault("SENSOR_004", "ERROR")
   ce --> fm: should_mute=true (not representative)

   == Query Result ==
   src -> fm: ListFaults(include_clusters=true)
   fm --> src: [SENSOR_003]\nclusters: [{id: "sensor_storm_1",\n  fault_codes: [001,002,003,004],\n  representative: "SENSOR_003"}]
   @enduml

**Rules match by fault code across reporting nodes.** A root cause reported by one
node mutes, and with ``auto_clear_with_root`` auto-clears, the matching symptoms
reported by any other node inside the window. An auto-cluster collects the matching
faults of every node. The relations hold fault records, not codes: for a code
configured with ``per_source: true`` each reporting node has its own record. For any
other code there is one shared record, and that record is what is muted or cleared.

A root cause lists the symptom records reported within ``window_ms`` of its latest
report. A new report of a root cause that is still active renews that window and keeps
its list. A record that is cleared or ends leaves the list of every root cause, so the
list holds only records of the current occurrence.

- With ``mute_symptoms: true`` the listed records are muted: hidden from the default
  listing and shown under ``include_muted``. They stay muted until the root cause ends.
  The cascade of ``auto_clear_with_root`` clears exactly the records the root cause muted.
- With ``mute_symptoms: false`` the listed records are not muted. The cascade of
  ``auto_clear_with_root`` still clears the records the root cause lists.

Clearing the root cause ends its relations. A ``ClearFault`` without
``skip_correlation_auto_clear`` and a root cause that heals both cascade one level: the
symptoms whose relation was made by a rule with ``auto_clear_with_root`` are cleared
with it. Another rule that lists the same root cause code does not decide for them. With the flag, or
when a cascade clears the root cause, its symptoms are not cleared: they are released
and keep their status. A symptom that another root record still holds is neither
cleared nor released.

A record stays muted while any root cause that lists it under a muting rule, or its
active ``show_as_single`` cluster, still mutes it. When the relation that muted it ends,
a record that no other relation mutes is unmuted and shows in the default listing again.
The reason shown under ``include_muted`` names the relation that mutes it now.
Of several muting relations, the one the symptom was last tied to names the root cause. Its ``delay_ms`` is the
time from the root cause's latest report to the symptom's latest report inside the window,
and the report's result and ``include_muted`` show the same value. While a record is muted,
a new report of it publishes no fault event, also after the root cause's window.

.. note::

   Relations, muting and the cascade live in the fault manager's memory only. After a
   restart, also with SQLite or PostgreSQL storage, the stored records come back without
   them: every record is listed, ``muted_count`` is 0, and a ``ClearFault`` of a former
   root cause clears no symptoms (no ``auto_cleared_codes``) until the root cause and its
   symptoms are reported again.

Quick Start
-----------

1. **Create a correlation configuration file:**

   .. code-block:: yaml

      # correlation.yaml
      correlation:
        enabled: true
        default_window_ms: 500

        patterns:
          motor_errors:
            codes: ["MOTOR_*"]
          sensor_errors:
            codes: ["SENSOR_*"]

        rules:
          - id: estop_cascade
            name: "E-Stop Cascade"
            mode: hierarchical
            root_cause:
              codes: ["ESTOP_001"]
            symptoms:
              - pattern: motor_errors
            window_ms: 2000
            mute_symptoms: true
            auto_clear_with_root: true

2. **Start the fault manager with correlation enabled:**

   .. code-block:: bash

      ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args \
        -p correlation.config_file:=/path/to/correlation.yaml

3. **Query faults with correlation data:**

   .. code-block:: bash

      curl "http://localhost:8080/api/v1/faults?include_muted=true"

Configuration Reference
-----------------------

Top-Level Settings
~~~~~~~~~~~~~~~~~~

.. list-table::
   :widths: 25 15 60
   :header-rows: 1

   * - Parameter
     - Default
     - Description
   * - ``enabled``
     - ``false``
     - Enable/disable fault correlation
   * - ``default_window_ms``
     - ``500``
     - Default time window for correlation rules (ms)

Patterns Section
~~~~~~~~~~~~~~~~

Patterns define reusable groups of fault codes with wildcard support:

.. code-block:: yaml

   patterns:
     motor_errors:
       codes: ["MOTOR_COMM_*", "MOTOR_TIMEOUT_*"]
     drive_faults:
       codes: ["DRIVE_*", "INVERTER_*"]
     sensor_errors:
       codes: ["SENSOR_*"]

**Wildcard syntax:**

- ``*`` matches any sequence of characters
- ``MOTOR_*`` matches ``MOTOR_001``, ``MOTOR_OVERHEAT``, etc.
- Exact codes (without ``*``) use fast string comparison

Hierarchical Mode
-----------------

Hierarchical mode identifies root cause → symptom relationships.

.. code-block:: yaml

   rules:
     - id: estop_cascade
       name: "E-Stop Cascade"
       mode: hierarchical
       root_cause:
         codes: ["ESTOP_001", "ESTOP_002"]
       symptoms:
         - pattern: motor_errors
         - pattern: drive_faults
       window_ms: 2000
       mute_symptoms: true
       auto_clear_with_root: true

.. list-table::
   :widths: 25 15 60
   :header-rows: 1

   * - Parameter
     - Default
     - Description
   * - ``root_cause.codes``
     - (required)
     - Fault codes that trigger this rule
   * - ``symptoms``
     - (required)
     - List of pattern references for symptom faults
   * - ``window_ms``
     - ``default_window_ms``
     - Time window to look for symptoms after root cause
   * - ``mute_symptoms``
     - ``true``
     - Hide symptom faults from normal queries
   * - ``auto_clear_with_root``
     - ``true``
     - Auto-clear symptoms when root cause is cleared or heals

**How it works:**

1. When ``ESTOP_001`` is reported, it's marked as a root cause
2. Any ``MOTOR_*`` or ``DRIVE_*`` faults within 2000ms are marked as symptoms
3. Symptoms are muted (not shown in default fault list)
4. Clearing ``ESTOP_001`` auto-clears all its symptoms, and so does ``ESTOP_001`` healing
   through PASSED reports. The cascade goes one level: a symptom that is itself a root cause
   releases its own symptoms, they are unmuted and keep their status
5. Every end of a root cause ends its relations. A root cause cleared with
   ``skip_correlation_auto_clear``, or one that heals under a rule without
   ``auto_clear_with_root``, leaves its symptoms standing: they are unmuted, show in the default
   listing again, and the root cause no longer mutes later reports

A code that matches ``root_cause.codes`` is never a symptom of the same rule, even when a
pattern in ``symptoms`` matches it. It can still be a symptom of another rule.

Auto-Cluster Mode
-----------------

Auto-cluster mode groups similar faults into clusters.

.. code-block:: yaml

   rules:
     - id: sensor_storm
       name: "Sensor Storm"
       mode: auto_cluster
       match:
         - pattern: sensor_errors
       min_count: 3
       window_ms: 2000
       show_as_single: true
       representative: highest_severity

.. list-table::
   :widths: 25 15 60
   :header-rows: 1

   * - Parameter
     - Default
     - Description
   * - ``match``
     - (required)
     - List of pattern references for faults to cluster
   * - ``min_count``
     - ``3``
     - Minimum faults needed to form a cluster
   * - ``window_ms``
     - ``default_window_ms``
     - Time window for clustering faults
   * - ``show_as_single``
     - ``true``
     - Show cluster as single fault (mute non-representatives)
   * - ``representative``
     - ``highest_severity``
     - How to select the cluster representative:
       ``first``, ``most_recent``, or ``highest_severity``

**How it works:**

1. First ``SENSOR_*`` fault starts a potential cluster
2. Additional ``SENSOR_*`` faults within 2000ms join the cluster
3. When 3+ faults accumulate, cluster becomes active
4. Only the representative fault is shown; the other members are muted. They are hidden
   from the default listing and show under ``include_muted``. Muting is display only:
   ``GetFault`` returns a muted member's record exactly as it would return it unmuted.
5. When the representative changes, the current representative is shown and the previous
   one is muted. A member that escalates under ``highest_severity``, or a newer member
   under ``most_recent``, becomes the shown one. When the shown member is cleared, the
   next representative the policy selects is shown.
6. A cluster ends when its last member is cleared. A member that stops being muted keeps
   its status: nothing is cleared for the operator.

Querying Correlation Data
-------------------------

**Basic query (includes counts):**

.. code-block:: bash

   curl http://localhost:8080/api/v1/faults

Response always includes:

.. code-block:: javascript

   {
     "faults": [...],  // fault objects
     "count": 5,
     "muted_count": 12,
     "cluster_count": 2
   }

**With muted fault details:**

.. code-block:: bash

   curl "http://localhost:8080/api/v1/faults?include_muted=true"

.. code-block:: javascript

   {
     "faults": [...],  // fault objects
     "muted_count": 12,
     "muted_faults": [
       {
         "fault_code": "MOTOR_COMM_001",
         "root_cause_code": "ESTOP_001",
         "root_cause_source_id": "/safety/estop_monitor",
         "rule_id": "estop_cascade",
         "delay_ms": 150,
         "source_id": "/powertrain/motor_controller"
       }
     ]
   }

**With cluster details:**

.. code-block:: bash

   curl "http://localhost:8080/api/v1/faults?include_clusters=true"

.. code-block:: javascript

   {
     "faults": [...],  // fault objects
     "cluster_count": 2,
     "clusters": [
       {
         "cluster_id": "sensor_storm_1",
         "rule_id": "sensor_storm",
         "rule_name": "Sensor Storm",
         "representative_code": "SENSOR_CRITICAL_001",
         "representative_severity": "CRITICAL",
         "fault_codes": ["SENSOR_001", "SENSOR_002", "SENSOR_CRITICAL_001"],
         "first_at": "2026-01-19T10:00:00Z",
         "last_at": "2026-01-19T10:00:01Z"
       }
     ]
   }

**Auto-clear on root cause resolution:**

.. code-block:: bash

   curl -X DELETE http://localhost:8080/api/v1/faults/ESTOP_001

.. code-block:: json

   {
     "success": true,
     "fault_code": "ESTOP_001",
     "auto_cleared_codes": ["MOTOR_COMM_001", "MOTOR_TIMEOUT_002", "DRIVE_001"]
   }

.. note::

   **Per-entity DELETE opts out of the cascade.** The same record cleared
   via ``DELETE /api/v1/{entity-path}/faults/ESTOP_001`` clears only that
   record - ``auto_cleared_codes`` will be empty in the response. The
   gateway sets ``ClearFault.srv``'s ``skip_correlation_auto_clear`` to
   ``true`` on per-entity routes so that an operator with access to one
   entity cannot cascade-clear correlated symptom faults reported by apps
   in other entities. The cleared root cause ends its relations: the
   symptoms it muted are unmuted and show on their own entities again.

   There is no global ``DELETE /api/v1/faults/{fault_code}`` route over
   HTTP: a bare ``per_source`` fault code names as many records as there
   are sources reporting it, so it is not an address. ``DELETE /api/v1/faults``
   clears every record and takes no code. To get the cascade for one
   record, call the service directly and set ``skip_correlation_auto_clear``
   to ``false`` alongside that record's ``fault_code`` and ``source_id``
   (see ``ros2_medkit_msgs`` ``ClearFault.srv``).

Example: Complete Configuration
-------------------------------

.. code-block:: yaml

   # /etc/ros2_medkit/correlation.yaml
   correlation:
     enabled: true
     default_window_ms: 500

     patterns:
       motor_errors:
         codes: ["MOTOR_COMM_*", "MOTOR_TIMEOUT_*", "MOTOR_OVERHEAT_*"]
       drive_faults:
         codes: ["DRIVE_*", "INVERTER_*"]
       sensor_errors:
         codes: ["SENSOR_*"]
       battery_warnings:
         codes: ["BATTERY_LOW", "BATTERY_CRITICAL"]

     rules:
       # E-Stop causes motor and drive shutdowns
       - id: estop_cascade
         name: "E-Stop Cascade"
         mode: hierarchical
         root_cause:
           codes: ["ESTOP_001", "ESTOP_002"]
         symptoms:
           - pattern: motor_errors
           - pattern: drive_faults
         window_ms: 2000
         mute_symptoms: true
         auto_clear_with_root: true

       # Battery critical causes low battery warnings
       - id: battery_cascade
         name: "Battery Cascade"
         mode: hierarchical
         root_cause:
           codes: ["BATTERY_CRITICAL"]
         symptoms:
           - pattern: battery_warnings
         window_ms: 1000

       # Group sensor storms
       - id: sensor_storm
         name: "Sensor Storm"
         mode: auto_cluster
         match:
           - pattern: sensor_errors
         min_count: 3
         window_ms: 2000
         show_as_single: true
         representative: highest_severity

Troubleshooting
---------------

**Symptoms not being muted**

- Check that ``mute_symptoms: true`` is set
- Verify the symptom fault code matches a pattern in ``symptoms``
- Ensure the symptom occurs within ``window_ms`` of the root cause
- Check fault manager logs for correlation matches

**Cluster not forming**

- Verify ``min_count`` faults have occurred within ``window_ms``
- Check that fault codes match patterns in ``match``
- Clusters only become "active" after reaching ``min_count``

**Root cause not detected**

- Verify the fault code exactly matches one in ``root_cause.codes``
- Wildcards in ``root_cause.codes`` are supported

**Configuration validation**

The fault manager validates configuration on startup. Check logs for:

.. code-block:: text

   [WARN] Rule 'my_rule' references unknown pattern: missing_pattern
   [ERROR] Hierarchical rule 'my_rule' has no root_cause codes

See Also
--------

- :doc:`snapshots` - Capture topic data when faults are confirmed
- :doc:`../requirements/specs/faults` - Fault API requirements
- `FaultManager README <https://github.com/selfpatch/ros2_medkit/blob/main/src/ros2_medkit_fault_manager/README.md>`_ - Detailed configuration reference
