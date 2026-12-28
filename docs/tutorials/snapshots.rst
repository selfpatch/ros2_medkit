Configuring Snapshot Capture
============================

This tutorial shows how to configure snapshot capture to automatically
preserve topic data when faults are confirmed, enabling post-mortem debugging.

.. contents:: Table of Contents
   :local:
   :depth: 2

Overview
--------

When a fault transitions to CONFIRMED status, the system automatically
captures data from ROS 2 topics. This snapshot preserves the system state
at the moment of fault occurrence, similar to:

- **AUTOSAR DEM freeze frames** - diagnostic data captured at fault detection
- **SOVD environment data** - system context for fault analysis

Snapshots are useful for:

- Debugging intermittent faults that are hard to reproduce
- Understanding system state when a fault occurred
- Post-mortem analysis without real-time access to the robot

Capture works out of the box with **zero configuration**: when no explicit
snapshot config matches a fault code, the faulting entity's own data is
captured by default (see :ref:`entity-default-freeze-frames`). Explicit
configuration always overrides the zero-config fallback when present.

.. note::

   By default, clearing a fault deletes its **value snapshots**, the per-topic
   JSON captures this tutorial configures. Every clear reaches storage the same
   way, whatever asked for it: the per-fault
   ``DELETE /api/v1/apps/{app_id}/faults/{fault_code}`` route (``components``,
   ``areas`` and ``functions`` carry the same one, though there is no global
   ``DELETE /api/v1/faults/{code}``), the bulk
   ``DELETE /api/v1/apps/{app_id}/faults`` and ``DELETE /api/v1/faults``, the
   ``~/clear_fault`` service, and the correlation cascade, which clears a root
   cause's symptoms with no clear addressed to them. The OPC UA plugin calls
   that same service when a threshold alarm de-asserts, so a value going back
   in range clears the fault the way an operator does; a native AlarmCondition
   clears that way only once the operator has acknowledged it (and confirmed
   it, unless ``require_confirm_for_clear`` is off), and stays CONFIRMED until
   then. A plugin that de-asserts with a PASSED report instead, as the graph
   watchdog does, goes through debounce and healing, and nothing on that path
   deletes the snapshots: with ``healing_enabled`` the fault heals once its
   counter reaches ``healing_threshold``, without it (the default) it stays
   CONFIRMED, and its snapshots stay either way. Starting with healing disabled, globally or for
   a code through its own ``healing_enabled: false``, takes the value snapshots
   of that code's leftover HEALED rows as it reclassifies them, without a clear
   at all. ``snapshots.retain_on_clear: true`` keeps the value snapshots
   across all of it, and only those. The rosbag recording is not covered by that
   setting. A clear removes the fault's link to each of its recordings under
   ``snapshots.rosbag.auto_cleanup``, unless that is off or
   ``snapshots.rosbag.max_bags_per_fault`` keeps a history; a recording is
   deleted with its last link. A retention rule's ``max_bags`` replaces
   ``max_bags_per_fault`` for the faults it covers. The cap
   then governs retention, except at ``0`` (unlimited), where only
   ``snapshots.rosbag.max_total_storage_mb`` bounds it. A retention rule's
   ``on_cleared`` (``keep`` or ``delete``) overrides all of this for the faults it
   covers, and its ``on_healed: delete`` removes the fault's links when the
   fault heals. Its ``max_age_sec`` (``active``, ``healed``, ``cleared``) removes the
   fault's link to the recording once the fault's last FAILED report is older than
   the limit of its status; the recording goes with its last link.

Quick Start
-----------

1. **Start the fault manager with snapshot capture enabled:**

   .. code-block:: bash

      ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args \
        -p snapshots.enabled:=true \
        -p snapshots.default_topics:="['/odom', '/battery_state']"

2. **Start the gateway:**

   .. code-block:: bash

      ros2 launch ros2_medkit_gateway gateway.launch.py

3. **When a fault is confirmed, read its snapshots from the fault itself:**

   They are returned inline, under ``environment_data.snapshots``.

   .. code-block:: bash

      curl http://localhost:8080/api/v1/apps/motor_controller/faults/MOTOR_OVERHEAT

Configuration Options
---------------------

Configure snapshot capture via fault manager parameters:

.. list-table::
   :widths: 30 15 55
   :header-rows: 1

   * - Parameter
     - Default
     - Description
   * - ``snapshots.enabled``
     - ``true``
     - Enable/disable snapshot capture
   * - ``snapshots.default_topics``
     - ``[]``
     - Topics to capture for all faults (empty entries are ignored)
   * - ``snapshots.entity_default``
     - ``true``
     - Zero-config fallback: when no explicit config matches a fault code,
       capture the reporting source node's own published topics. Set to
       ``false`` to opt out (unconfigured faults then get no freeze-frame).
   * - ``snapshots.config_file``
     - ``""``
     - Path to YAML config for fault-specific topics
   * - ``snapshots.timeout_sec``
     - ``1.0``
     - Timeout waiting for topic message
   * - ``snapshots.max_message_size``
     - ``65536``
     - Maximum message size in bytes (larger messages skipped)
   * - ``snapshots.background_capture``
     - ``false``
     - Use background subscriptions (caches latest message). A topic that
       appears after the fault manager starts is subscribed once it does.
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
       than the cap is kept anyway rather than torn, since half a freeze frame
       is indistinguishable from topics that were silent. Set to 0 for
       unlimited.
   * - ``snapshots.retain_on_clear``
     - ``false``
     - Keep a fault's value snapshots when it is acknowledged. ``false`` is the
       historical behaviour: clearing a fault deletes them. Turn it on together
       with ``rosbag.max_bags_per_fault``, or acknowledging leaves the fault
       holding recordings whose matching readings are gone. Independent of
       ``max_per_fault``, which still bounds growth either way.
   * - ``snapshots.capture_pool_size``
     - ``2``
     - Max concurrent capture threads under a fault storm (>= 1). This parallelizes
       freeze-frame snapshot capture only; rosbag capture stays single-writer
       regardless of this value - correlated faults confirming inside one
       post-roll window share a single recording.
   * - ``snapshots.capture_queue_depth``
     - ``16``
     - Max pending captures before the full-queue policy applies (>= 1).
   * - ``snapshots.capture_queue_full_policy``
     - ``reject_newest``
     - Which capture a full queue drops among those with the lowest retention priority:
       ``reject_newest`` (the newest) or ``drop_oldest`` (the oldest). Without retention rules
       every priority is equal.

.. _snapshot-subscription-qos:

Latched Topics and Subscription QoS
-----------------------------------

An on-demand capture subscribes with the QoS the topic's publishers offer at
that moment: reliable when every publisher is reliable, transient-local when
every publisher is transient-local, best-effort and volatile otherwise.
``snapshots.rosbag.qos_match`` applies the same rule to recordings, so a
fault's freeze frame and its recording see the same topics.

The transient-local part is what captures a latched topic. A map, a mode, a
setpoint or ``/tf_static`` is published once and then stays silent; its
publisher retains that sample and hands it only to a subscription that asks
for transient-local durability. When a latched publisher retains several
samples (history depth above one), the freeze frame holds the newest of them:
on-demand capture keeps listening until no sample has arrived for 100 ms, or
until 300 ms after the first sample when the topic is also published more
often than every 100 ms and so never goes quiet. Each latched topic therefore
adds 100 to 300 ms to a capture. The retained sample still has to arrive
within ``snapshots.timeout_sec``, like any other message; with
``snapshots.background_capture`` it is cached as soon as it arrives, ahead of
the fault.

A freeze frame holds one message per topic, the last one received. Each
latched publisher of a topic hands over its own retained sample, so with
several of them the frame holds what one publisher retains, and not
necessarily the one that published last. ``/tf_static`` with more than one
static broadcaster is the usual case: the frame holds the transforms of one
broadcaster only.

With ``snapshots.background_capture`` a subscription is created once per
topic and its QoS is not refreshed, while the topic's publishers come and go.
A background subscription is therefore best-effort and volatile, which matches
any publisher, with one exception: a latched topic, one whose publishers all
offer reliable and transient-local, is subscribed reliable and
transient-local. Two limits remain:

- A topic that was latched when the subscription was created stays subscribed
  that way. A publisher that joins it later without offering both is not
  heard.
- A subscription created while the topic has no publisher (the graph knows the
  topic from its subscribers only) is best-effort and volatile. It receives
  what a publisher sends once the two have discovered each other, but not a
  sample that publisher sent before then.

Advanced Configuration
----------------------

For fault-specific topic capture, create a YAML configuration file:

.. code-block:: yaml

   # snapshots.yaml
   fault_specific:
     MOTOR_OVERHEAT:
       - /joint_states
       - /motor/temperature
     BATTERY_LOW:
       - /battery_state
       - /power_management/status

   patterns:
     "MOTOR_.*":
       - /joint_states
       - /cmd_vel
     "SENSOR_.*":
       - /diagnostics

**Topic Resolution Priority:**

1. ``fault_specific`` - Exact match for fault code
2. ``patterns`` - Regex pattern match (first matching pattern wins)
3. ``default_topics`` - Fallback for all faults
4. Entity-default - zero-config fallback when nothing above matches
   (``snapshots.entity_default``, on by default)

**Launch with config file:**

.. code-block:: bash

   ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args \
     -p snapshots.enabled:=true \
     -p snapshots.config_file:=/path/to/snapshots.yaml \
     -p snapshots.default_topics:="['/diagnostics']"

.. _entity-default-freeze-frames:

Zero-Config Entity Freeze-Frames
--------------------------------

With no snapshot configuration at all, every confirmed fault still carries
at-fault-time context: the faulting entity's own current data. Two paths
cover the two kinds of entities, both on by default with an opt-out flag,
and explicit config (``fault_specific`` / ``patterns`` / ``default_topics``)
always wins when it matches.

**ROS-backed entities** (``snapshots.entity_default``, fault manager): when
no explicit config matches the fault code, the fault manager captures the
topics *published by the fault's reporting source node(s)* (resolved from
``source_id``), excluding per-node noise (``/rosout``,
``/parameter_events``) and capped at 16 topics. These captures always sample
on demand, even when ``snapshots.background_capture`` is enabled, because
the topics are not known until the fault confirms. If the source is not a
live node (e.g. a plugin entity id) or publishes nothing, no freeze-frame
row is written.

**Plugin-backed entities** (``entity_freeze_frame.enabled``, gateway): PLC
apps bridged by protocol plugins report faults under their bare SOVD entity
id and their live values are not ROS topics, so the fault manager cannot
capture them. Instead, the gateway snapshots the entity's data values as
served by the owning plugin (its ``DataProvider``, i.e. the latest polled
values) when the fault confirms, and merges them into the fault detail's
``environment_data.snapshots`` as a standard ``freeze_frame`` entry named
after the entity - unless the fault manager already captured a freeze-frame
for that fault (explicit config wins). When the entity reports its link down
(the loss-of-comms case), the frozen values are the plugin's last known ones
and may predate the confirmation by the length of the outage. The entry's
``x-medkit`` block carries ``connected: false`` only when the plugin's payload
has a link flag. When the payload has its own timestamp, the block also carries
it as ``source_timestamp``, next to ``captured_at``. A route payload gives both
at its top level and a ``DataProvider`` payload in its own ``x-medkit`` block.
The OPC UA plugin's ``DataProvider`` payload has that block, so its frames carry
both. While the link is down the poller does not update the snapshot time, so
``source_timestamp`` is the time of the last poll or data change before the
poller saw the link down, in seconds.

A fault reported under a component id (a bridge reports loss of comms under the
PLC runtime component's own id) is framed from the apps that component hosts
when the component yields no frame of its own: the gateway reads each app the
component hosts, by the app's entity id, and keeps one frame per app that has
values, named after the app and none for the component. An entity gets at most one
frame per fault, also when the fault lists both the component and the app as
reporting sources. An app with no values, such as one that only hosts
alarms, adds no frame, and a component hosting only such apps gets none. A
source that yields its own frame is not descended into, and the descent goes
one level only. These frames are stored, reloaded and judged at start like any
other frame, and a confirmed fault with no frame is read through the same
descent by the catch-up below.

A frame stays after the fault is cleared, and a new confirmation of the
fault reads the entity again and replaces it. When that read gets no values,
a confirmation of a new occurrence drops the previous occurrence's frame and
logs a warning, so the fault has no frame; a confirmation of the same
occurrence keeps it. With
``entity_freeze_frame.storage.path`` set, a frame also survives a gateway
restart: the gateway writes it to that SQLite file when it captures it, loads
it at start, and serves it exactly as it was captured, with its original
``captured_at`` and its ``capture_origin``. Put the file on a volume that
outlives the container, or leave the path empty and the frames go in
``entity_freeze_frames.db`` next to the trigger store
(``triggers.storage.path``). With neither set, or with ``triggers.storage.path``
set to ``:memory:``, the frames are process memory only, and a restart loses
them. The file belongs to one gateway. Do not share
it between gateways: at start, each gateway drops the frames of faults its own
fault manager does not hold.

Frames belong to a fault record: the fault code and its owner, the reporting
source of a ``per_source`` record or ``*`` for a shared one. A record's frame
holds the values of each of its reporting sources. A ``per_source`` code
reported by two entities has two records, and each keeps its own frame,
occurrence, muting and stored rows. Everything below works per record. Each stored frame carries the fault manager's
occurrence of its record at capture: the record's ``occurrence_count`` and
``first_occurred``. The fault manager changes both only when a cleared record
fails again. At startup the
gateway asks the fault manager once for its faults of every status, muted ones
included, and judges every reloaded frame by that one answer. Until then the
fault detail serves no reloaded frame. When the fault manager does not answer,
the gateway logs the first failure as a warning and asks again every 5 s. Live confirmations are
captured in the meantime, and a live capture replaces the reloaded frame of its
record. So after a restart, a client that polls the fault detail first sees no
``freeze_frame`` for a reloaded fault, from about 10 s to as long as the fault
manager is down, and then the frame with its original ``captured_at``, older
than the restart.

- The fault lists the stored occurrence: the frame is kept as it is, with no
  read. Clocks play no part, so a gateway clock that differs from the fault
  manager's changes nothing.
- The record lists another occurrence (it cleared and failed again while the
  gateway was down): its frame is discarded, and the gateway logs a warning
  with the fault code, the entity, both occurrence counts and the status. The
  other records of the code keep their frames. A
  confirmed fault then gets a startup frame from the catch-up below; any other
  fault has no frame, since a read now would not show the values at that
  occurrence's confirmation.
- The fault manager no longer holds the fault in any status (its storage was
  replaced or wiped): the frame is dropped, and the gateway logs one warning
  that names up to 10 of those faults. When the fault manager lists no fault at
  all, nothing is dropped: a fault manager that lost its storage connection
  answers with an empty list. Such a frame leaves by eviction or by the next
  capture of its fault.
- A frame stored without an occurrence is kept, since nothing can be told
  from it.

Faults that are already confirmed when the gateway starts are caught up at
startup: from the same answer the gateway captures a frame for each confirmed,
plugin-backed fault that has no frame, so a device standing in fault across a
gateway restart still gets a frame. A fault whose frame of the same occurrence
was reloaded is not read: that frame is served as captured. A fault muted by
correlation is not framed at start, as live capture does not frame it either:
the fault manager publishes no confirm event for it. Catch-up frames carry
``"capture_origin": "startup"`` in their ``x-medkit`` block because their
values were read at gateway start. The fault may have confirmed long before,
since the fault manager persists faults. ``captured_at`` always stamps the
moment the values were read. Frames without the marker were
captured on the confirm edge. The gateway keeps frames for at most 256
faults, reloaded and captured together, and evicts the fault whose frame was
captured longest ago; a fault confirmed again counts from its new capture.
The catch-up does not evict a frame to make room, and its warning names up
to 10 of the faults it left without one. Disable with:

.. code-block:: bash

   ros2 run ros2_medkit_gateway gateway_node --ros-args \
     -p entity_freeze_frame.enabled:=false

A plugin entity's values are not a ROS message, so ``topic`` and
``message_type`` are empty on these frames. ``x-medkit.source`` names the
capture path instead, so a consumer can still tell where the values came
from:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - ``x-medkit.source``
     - Meaning
   * - ``plugin_data_provider``
     - Read through the owning plugin's ``DataProvider::list_data``.
   * - ``plugin_x_plc_data_route``
     - Read by dispatching the owning plugin's own ``x-plc-data`` route
       in-process (plugins that export no ``DataProvider``).

The field is absent on freeze-frames captured by the fault manager from a ROS
topic. Those carry a real ``topic`` and ``message_type`` instead.

Example plugin-entity freeze-frame in the fault response:

.. code-block:: json

   {
     "type": "freeze_frame",
     "name": "beckhoff_plc_app",
     "data": {"tank_level": 87.5, "pump_running": true},
     "x-medkit": {
       "topic": "",
       "message_type": "",
       "source": "plugin_x_plc_data_route",
       "full_data": {"tank_level": 87.5, "pump_running": true},
       "captured_at": "2026-07-14T12:00:00.000Z"
     }
   }

Querying Snapshots
------------------

Snapshots are included inline in the fault response as ``environment_data``:

**Get fault details with snapshots:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/motor_controller/faults/MOTOR_OVERHEAT

**Response:**

.. code-block:: json

   {
     "item": {
       "code": "MOTOR_OVERHEAT",
       "fault_name": "Motor temperature exceeded threshold",
       "severity": 2,
       "status": {
         "aggregatedStatus": "active",
         "testFailed": "1",
         "confirmedDTC": "1"
       }
     },
     "environment_data": {
       "extended_data_records": {
         "first_occurrence": "2026-02-04T10:30:00.000Z",
         "last_occurrence": "2026-02-04T10:35:00.000Z"
       },
       "snapshots": [
         {
           "type": "freeze_frame",
           "name": "motor_temperature",
           "data": 85.5,
           "x-medkit": {
             "topic": "/motor/temperature",
             "message_type": "sensor_msgs/msg/Temperature",
             "full_data": {"temperature": 85.5, "variance": 0.1},
             "captured_at": "2026-02-04T10:30:00.123Z"
           }
         },
         {
           "type": "rosbag",
           "name": "fault_recording",
           "bulk_data_uri": "/apps/motor_controller/bulk-data/rosbags/fault_MOTOR_OVERHEAT_1738664999000",
           "size_bytes": 1234567,
           "duration_sec": 6.0,
           "format": "mcap"
         }
       ]
     },
     "x-medkit": {
       "occurrence_count": 3,
       "reporting_sources": ["/powertrain/motor_controller"]
     }
   }

**Snapshot Types:**

- ``freeze_frame``: Data captured at fault confirmation (JSON format). Entity
  frames caught up for faults that predate the gateway are captured at
  gateway start instead, marked ``x-medkit.capture_origin: startup``; a
  plugin entity that reports its link down contributes its last known values,
  marked ``connected: false`` in ``x-medkit`` when the plugin's payload carries
  a link flag
- ``rosbag``: Recording file available via bulk-data endpoint (binary format).
  One entry per recording the fault kept, newest first, each addressed by its own
  ``bulk_data_uri``. With the default ``max_bags_per_fault`` of ``1`` there is at
  most one.

**Get snapshots from fault response using jq:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/motor_controller/faults/MOTOR_OVERHEAT | \
     jq '.environment_data.snapshots'

Example Workflow
----------------

This example demonstrates the complete snapshot capture workflow.

**1. Configure and start the fault manager:**

.. code-block:: bash

   ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args \
     -p snapshots.enabled:=true \
     -p snapshots.default_topics:="['/odom']"

**2. Start a node that publishes odometry:**

.. code-block:: bash

   ros2 topic pub /odom nav_msgs/msg/Odometry \
     "{pose: {pose: {position: {x: 1.5, y: 2.0}}}}" -r 10

**3. Report a fault (it will be confirmed immediately by default):**

.. code-block:: bash

   ros2 service call /fault_manager/report_fault ros2_medkit_msgs/srv/ReportFault \
     "{fault_code: 'NAV_ERROR', event_type: 0, severity: 2, \
       description: 'Navigation failed', source_id: '/nav_node'}"

**4. Query the captured snapshot:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/nav_node/faults/NAV_ERROR | \
     jq '.environment_data.snapshots'

The response will contain the odometry data that was captured at the
moment the fault was confirmed.

Troubleshooting
---------------

**No snapshots captured**

- Verify ``snapshots.enabled`` is ``true``
- Check that configured topics exist and are publishing. A latched topic does
  not have to be: the sample its publisher retains is captured (see
  :ref:`snapshot-subscription-qos`)
- Increase ``snapshots.timeout_sec`` for slow-publishing topics
- Check fault manager logs for capture errors

**Empty topics object in response**

- The fault may have been cleared (value snapshots are deleted on clear unless
  ``snapshots.retain_on_clear`` is enabled)
- No topics were configured for this fault code
- All configured topics timed out or exceeded size limit

**Snapshot data truncated**

- Message exceeded ``snapshots.max_message_size``
- Increase the limit or filter to smaller topics

**Wrong topics captured**

- Check topic resolution priority (fault_specific > patterns > default)
- Verify regex patterns in config file are correct

Rosbag Capture (Time-Window Recording)
--------------------------------------

In addition to JSON snapshots, you can enable **rosbag capture** for "black box"
style recording. This continuously buffers messages in memory and flushes them
to a bag file when a fault is confirmed. When the fault is cleared, its link to
each of its recordings is removed, unless ``snapshots.rosbag.auto_cleanup`` is
off or ``snapshots.rosbag.max_bags_per_fault`` keeps a history, which takes over
the retention decision. A recording is deleted with its last link. A retention
rule's ``max_bags`` replaces ``max_bags_per_fault`` for the faults it covers, and
its ``on_cleared`` (``keep`` or ``delete``) overrides the clear decision. A rule's
``on_healed: delete`` removes the fault's links when the fault heals, and its
``max_age_sec`` removes the fault's link to a recording once the fault's last
FAILED report is older than the limit of its status.

**Key differences from JSON snapshots:**

.. list-table::
   :widths: 25 35 40
   :header-rows: 1

   * - Feature
     - JSON Snapshots
     - Rosbag Capture
   * - Data format
     - JSON (human-readable)
     - Binary (native ROS 2)
   * - Time coverage
     - Point-in-time (at confirmation)
     - Time window (before + after fault)
   * - Message fidelity
     - Converted to JSON
     - Original serialization preserved
   * - Playback
     - N/A
     - ``ros2 bag play``
   * - Default
     - Enabled
     - Disabled

Enabling Rosbag Capture
^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: bash

   ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args \
     -p snapshots.rosbag.enabled:=true \
     -p snapshots.rosbag.duration_sec:=5.0 \
     -p snapshots.rosbag.duration_after_sec:=1.0

This captures 5 seconds of data **before** the fault and 1 second **after**.

Rosbag Configuration Options
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. list-table::
   :widths: 35 15 50
   :header-rows: 1

   * - Parameter
     - Default
     - Description
   * - ``snapshots.rosbag.enabled``
     - ``false``
     - Enable rosbag capture. When enabled, the system continuously buffers
       messages in memory and writes them to a bag file when faults are confirmed.
   * - ``snapshots.rosbag.duration_sec``
     - ``5.0``
     - Ring buffer duration in seconds. This determines how much history is
       preserved before the fault confirmation. Larger values provide more
       context but consume more memory.
   * - ``snapshots.rosbag.duration_after_sec``
     - ``1.0``
     - Post-fault recording duration. After a fault is confirmed, recording
       continues for this many seconds to capture immediate system response.
       A fault confirming while this window is still running attaches to the
       in-flight recording and shares its bag, with one metadata entry per
       fault. At most 32 faults attach on top of the first; any beyond that
       are recorded in the bag's data but get no per-fault entry (logged as
       a warning). A fault confirming just *after* the window closes gets a
       post-fault-only bag - see `Bursts and the Window Boundary`_ below.
   * - ``snapshots.rosbag.topics``
     - ``"entity"``
     - Topic selection mode:

       - ``"entity"`` - Default. Subscribe broadly for pre-roll, but on fault
         confirmation write only the faulting source node's topics (resolved from
         the fault's reporting source) plus ``/tf`` and ``/tf_static``. Falls back
         to the full buffer if the source is not a live node. A fault attaching
         to an in-flight recording adds its own node's topics from that point
         on (or widens the recording to all topics if its scope is unresolved).
       - ``"config"`` - Use same topics as JSON snapshots (from config file)
       - ``"all"`` or ``"auto"`` - Auto-discover and record all available topics
       - ``"explicit"`` - Use only topics from ``include_topics`` list

       .. note::

          The default changed from ``"config"`` to ``"entity"`` so an enabled black
          box produces a useful, fault-scoped bag with no per-topic configuration.
          Set ``topics: "config"`` to restore the previous behavior.

          Faults reported by the ``diagnostic_bridge`` carry the bridge's own node
          as the source, so in ``entity`` mode the bag is scoped to the bridge
          (e.g. ``/diagnostics``) rather than the node that actually failed. Use a
          manual mode if you need a different scope for bridge-sourced faults.
   * - ``snapshots.rosbag.include_topics``
     - ``[]``
     - Explicit list of topics to record (only used when ``topics: "explicit"``).
       Example: ``["/odom", "/joint_states", "/cmd_vel"]``
   * - ``snapshots.rosbag.exclude_topics``
     - ``[]``
     - Topics to exclude from recording (applies to all modes). Useful for
       filtering high-bandwidth topics like camera images.
   * - ``snapshots.rosbag.exclude_sensor_topics``
     - ``true``
     - In broad modes (``all``/``entity``), auto-exclude high-bandwidth sensor
       topics (image/points/depth/compressed) to bound memory. Dropped silently;
       ``include_topics`` re-adds any you specifically need.
   * - ``snapshots.rosbag.qos_match``
     - ``true``
     - Subscribe with each topic's publisher-offered QoS (reliable/transient-local
       where offered) for faithful capture, instead of forcing best-effort. The latest
       messages of a transient-local topic (``/tf_static``, a map) are written at the
       start of every bag, also when they left the ring buffer long ago.
   * - ``snapshots.rosbag.max_buffer_mb``
     - ``256``
     - In-memory ring-buffer cap; oldest buffered messages drop once exceeded, so a
       broad subscribe set cannot grow memory without bound.
   * - ``snapshots.rosbag.format``
     - ``"mcap"``
     - Bag storage format: ``"mcap"`` (default; opens directly in Foxglove and
       Lichtblick) or ``"sqlite3"`` (also what an unknown format string lands
       on). Neither is privileged: whichever is configured, an unavailable
       plugin falls back automatically to the other one, and capture disables
       itself only if neither loads. Both plugins are runtime dependencies of
       the package.
   * - ``snapshots.rosbag.storage_path``
     - ``""``
     - Directory for bag files. Empty string uses system temp directory
       (``/tmp``). Bags are named ``fault_{code}_{timestamp}/`` after the first
       fault of the recording; faults that attached during its post-roll window
       are served from that same directory. From a fault code of about 224
       characters the name keeps only a leading slice of the code, followed by
       a digest of the whole of it, so two long codes sharing a prefix are
       overwhelmingly unlikely to land on one directory. The threshold is not
       the 255-byte limit on a path component - at 224 the directory name is
       still only 244 bytes - but the room reserved inside that limit for the
       data file rosbag2 writes *within* the directory, which is named after
       it. Nothing reconstructs this name - the path is recorded in the
       database when the bag is written - so the shortening is not something
       callers need to reproduce.
   * - ``snapshots.rosbag.wait_for_snapshot``
     - ``false``
     - Keep a bag open after its window until the fault's snapshot is done, so that
       the bag holds the freeze frame. The recording is listed only then.
   * - ``snapshots.rosbag.auto_cleanup``
     - ``true``
     - Automatically delete a fault's bag when it is cleared. A recording
       shared by a burst of faults is deleted when the last fault referencing
       it clears. Set to ``false`` to retain bags for manual analysis. Has no
       effect for a fault whose cap is anything other than ``1`` (its retention
       rule's ``max_bags``, else ``max_bags_per_fault``): a history someone
       configured must not be what an acknowledgement takes away, so the cap
       governs retention there instead. A retention rule's ``on_cleared``
       (``keep`` or ``delete``) overrides it for the faults the rule covers.
   * - ``snapshots.rosbag.lazy_start``
     - ``false``
     - Controls when the ring buffer starts recording. See diagram below.
   * - ``snapshots.rosbag.max_bag_size_mb``
     - ``50``
     - Maximum size per bag file in MB. When exceeded, rosbag2 creates
       additional segment files. A recording split this way is fetched file by
       file, see :ref:`below <tutorial-split-recording>`.
   * - ``snapshots.rosbag.max_total_storage_mb``
     - ``500``
     - Total storage limit for all bag files. Without retention rules the
       oldest bags are deleted when this limit is exceeded, and the recording
       that was just written is never one of them: when it alone is over the
       limit it is kept, a warning is logged, and every older bag is deleted.
       With retention rules the bags go in their ranked order and
       ``over_quota: drop`` can drop the new recording. While their
       configuration is invalid nothing is deleted and a new recording that
       does not fit is dropped. See :ref:`rosbag-retention-rules`. A recording
       shared by a burst of faults counts once towards the total, and eviction
       removes a whole burst's bag at a time.
   * - ``snapshots.rosbag.max_bags_per_fault``
     - ``1``
     - Recordings kept per fault record (``0`` means unlimited). Past the cap the
       fault's oldest recording is dropped, and a bag is deleted only once no
       fault still references it (a burst shares one recording). ``1`` is the
       historical behaviour - each re-confirmation replaces the previous bag;
       ``3`` is a good starting point for an intermittent fault you are
       chasing. This is a fairness knob rather than a depth knob:
       ``max_total_storage_mb`` is the real disk bound, and a high value lets
       one flapping fault consume the budget and evict every other fault's
       recording. A retention rule's ``max_bags`` replaces it for the faults
       the rule covers.

Bursts and the Window Boundary
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Faults rarely arrive alone. One root cause produces a burst, and where each fault
of that burst lands relative to the previous ``duration_after_sec`` window decides
what it gets. There is only ever one recording open (one ring buffer, one writer),
so the three cases are:

.. list-table::
   :widths: 30 70
   :header-rows: 1

   * - When the fault confirms
     - What it gets
   * - No recording open, buffer holding history
     - A **full bag**: the buffered pre-fault history plus the post-fault window.
   * - Inside an open window
     - **Attached** to the in-flight recording - the same bag, with its own
       metadata entry. Up to 32 faults attach on top of the first.
   * - No recording open, buffer empty
     - A **post-fault-only bag**: its own recording holding just its
       ``duration_after_sec`` window. Usually because a window has just closed;
       also at startup, before anything has been published on a captured topic.

What decides between the first and the third case is simply whether anything is in
the buffer. Nothing is buffered while a window is open (messages go straight into the
open bag), and the flush that opened that bag had already emptied the buffer, so the
next fault to confirm can genuinely have no pre-fault history available.

How often that happens depends on ``topics``. The broad modes - ``all``, ``auto`` and
``entity``, which is the default - capture everything on the graph, including
``/fault_manager/events``; reporting a fault publishes an event there, so the act of
reporting refills the buffer and the next fault usually finds history after all. With
a narrowed capture (``explicit``, a topic list, ``config``, or a broad mode listing
``/fault_manager/events`` in ``exclude_topics``) the empty buffer is the normal shape
of a burst. It still gets a black box
covering how the system behaved *after* it failed, which is what the second fault
of a burst is usually investigated for. A fault that confirms before any captured
topic has published - right after startup, or under ``lazy_start`` - lands in the
same case for the same reason. The log names the cause:

.. code-block:: text

   No pre-fault data buffered for fault 'BRAKE_PRESSURE_LOW' - recording post-fault window only

Two consequences worth knowing:

- **With** ``duration_after_sec: 0`` **there is no window**, so a fault landing on
  an empty buffer gets no bag at all - there is neither history to write nor a
  window to record into. If bursts matter to you, keep a non-zero post-fault
  window.
- **A post-fault-only bag may contain no captured topic** if nothing publishes during
  the window (a quiet system, or a narrow ``topics`` filter). It then holds only the
  fault manager's own :ref:`/medkit/ records <rosbag-medkit-channels>`, and still
  finalises and downloads normally on both storage formats.

The stored ``duration_sec`` is the span the recording was open, not the configured
windows, so the two kinds of bag are easy to tell apart:

.. code-block:: bash

   ros2 service call /fault_manager/get_rosbag ros2_medkit_msgs/srv/GetRosbag \
     "{fault_code: 'BRAKE_PRESSURE_LOW'}"
   # duration_sec ~= duration_after_sec -> post-fault-only bag
   # anything longer                    -> the recording also holds pre-fault history

The rule is a hint, not a test. A full bag flushed from a buffer holding only the
last few milliseconds reports about as much as a post-fault-only one, so the two
overlap; read it together with the bag's contents rather than on its own.

Note the second rule has no upper bound, deliberately. The span can exceed
``duration_sec + duration_after_sec``: pruning is driven by message arrival rather
than by a timer, so when every captured topic stops publishing nothing prunes and the
buffer keeps its last window
until the next confirmation flushes it. That is intentional - the final messages
before a topic died are exactly what a black box is for - and the reported
duration reflects it.

It is a *recording* span and not a *content* span: a post-fault-only bag whose
window stayed quiet still reports its window rather than zero, because the useful
statement is "the black box covered these seconds and nothing was published"
rather than a bare ``0.0`` that would be indistinguishable from a broken artifact.

Understanding lazy_start Mode
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The ``lazy_start`` parameter controls when the ring buffer starts recording:

**lazy_start: false (default)** - Recording starts immediately at node startup.
Best for development and when you need maximum context for any fault.

.. uml::

   @startuml
   skinparam backgroundColor transparent
   participant "Ring Buffer" as RB
   participant "Fault Manager" as FM

   == Node Startup ==
   RB -> RB : Start recording
   note right of RB #LightGreen : Buffer active\n(continuous)

   ... time passes (messages buffered) ...

   == Fault Detected ==
   FM -> FM : PREFAILED
   note right of RB #LightGreen : duration_sec\nof data buffered

   FM -> FM : CONFIRMED
   FM -> RB : Flush buffer
   RB -> RB : Write pre-fault data
   note right of RB #LightBlue : Post-fault\nrecording

   ... duration_after_sec ...

   RB -> RB : Save bag file
   note right of RB #LightGreen : Resume\nbuffering
   @enduml

**lazy_start: true** - Recording only starts when a fault enters PREFAILED state.
Saves resources but may miss context if fault confirms before buffer fills.

.. uml::

   @startuml
   skinparam backgroundColor transparent
   participant "Ring Buffer" as RB
   participant "Fault Manager" as FM

   == Node Startup ==
   note right of RB #LightGray : Buffer inactive\n(saving resources)

   ... time passes (no recording) ...

   == Fault Detected ==
   FM -> FM : PREFAILED
   FM -> RB : Start buffer
   note right of RB #LightGreen : Recording\nstarts now

   ... buffer filling (may be < duration_sec) ...

   FM -> FM : CONFIRMED
   FM -> RB : Flush buffer
   RB -> RB : Write pre-fault data
   note right of RB #LightBlue : Post-fault\nrecording

   ... duration_after_sec ...

   RB -> RB : Save bag file
   note right of RB #LightGray : Buffer\ninactive
   @enduml

**When to use lazy_start: true:**

- Production systems with limited resources
- When faults have reliable PREFAILED → CONFIRMED progression
- Systems where most faults are debounced (enter PREFAILED first)

**When to use lazy_start: false:**

- Development and debugging
- When faults may skip PREFAILED state (severity 3 = CRITICAL)
- When maximum fault context is more important than resource usage

.. note::

   ``"mcap"`` (the default) opens directly in Foxglove and Lichtblick with no
   conversion step. ``"sqlite3"`` is also what an unknown format string lands
   on. Both ``rosbag2_storage_mcap`` and ``rosbag2_storage_default_plugins``
   (which carries the sqlite3 plugin) are runtime dependencies of the package,
   so both are installed alongside it, and neither is privileged over the
   other.

   You do not have to switch formats manually: if a configured backend's plugin
   is somehow still unavailable at startup, the FaultManager logs a warning
   naming the missing package and automatically falls back to the other
   backend for black-box capture. If neither storage backend is usable at all,
   rosbag capture self-disables (the node keeps running and freeze-frame
   snapshots are unaffected) instead of crashing.

Downloading Rosbag Files
^^^^^^^^^^^^^^^^^^^^^^^^

Rosbag files are downloaded via SOVD bulk-data endpoints.

**1. List available rosbags for an entity:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags

One item per **recording**, not per fault. A burst of correlated faults shares a
single recording and appears once, with every fault it covers listed in
``x-medkit.fault_codes``. A fault that confirmed several times contributes one
item per recording it kept (see ``max_bags_per_fault`` in the configuration
table above).

**Response:**

.. code-block:: json

   {
     "items": [
       {
         "id": "fault_MOTOR_OVERHEAT_1738664999000",
         "name": "fault_MOTOR_OVERHEAT_1738664999000 recording 2026-02-04T10:30:00.000Z",
         "mimetype": "application/x-mcap",
         "size": 1234567,
         "creation_date": "2026-02-04T10:30:00.000Z",
         "x-medkit": {
           "fault_codes": ["MOTOR_OVERHEAT"],
           "recording_id": "fault_MOTOR_OVERHEAT_1738664999000",
           "duration_sec": 6.0,
           "format": "mcap"
         }
       }
     ]
   }

**2. Download a specific rosbag:**

Use the ``bulk_data_uri`` from the fault response, or the descriptor ``id`` from
the listing. A URL carrying a bare fault code instead of a recording id still
resolves and serves that fault's newest recording, so addresses built before
recordings had their own identity keep working.

.. code-block:: bash

   # Using bulk_data_uri from fault response
   curl -O -J http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags/fault_MOTOR_OVERHEAT_1738664999000

The ``-J`` flag uses the server-provided filename from ``Content-Disposition`` header.

.. _tutorial-split-recording:

**A recording split across several files.** A recording larger than
``max_bag_size_mb`` is several storage files, and the download above serves the
first of them. The fault manager writes a ``manifest.json`` next to the files
when it closes the recording. It lists the files in order, with the size and
sha256 of each. In the listing, ``x-medkit.storage_files`` gives the number of
files, and ``"manifest": true`` says that the recording has a manifest. Fetch the
manifest, then each file by its position in it:

.. code-block:: bash

   BASE=http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags/fault_MOTOR_OVERHEAT_1738664999000

   curl -s $BASE/manifest -o manifest.json
   mkdir fault_MOTOR_OVERHEAT_1738664999000
   for i in $(seq 0 $(($(jq '.files | length' manifest.json) - 1))); do
     name=$(jq -r ".files[$i].name" manifest.json)
     curl -s $BASE/files/$i -o fault_MOTOR_OVERHEAT_1738664999000/$name
     echo "$(jq -r ".files[$i].sha256" manifest.json)  fault_MOTOR_OVERHEAT_1738664999000/$name" | sha256sum -c
   done

The directory now holds the storage files but no ``metadata.yaml``, so ROS 2
cannot open it as a bag yet. ``ros2 bag reindex`` reads the files and writes
``metadata.yaml`` again:

.. code-block:: bash

   ros2 bag reindex -s $(jq -r .format manifest.json) fault_MOTOR_OVERHEAT_1738664999000
   ros2 bag info fault_MOTOR_OVERHEAT_1738664999000

An interrupted file download resumes with ``Range: bytes=<offset>-``. See
:ref:`rest-rosbag-recording-files` for the manifest fields and the error
answers.

**3. Play back the rosbag:**

A recording downloaded as one file plays from that file. A split recording
plays from its directory, once it is reindexed, so every file is played in
order:

.. code-block:: bash

   ros2 bag play fault_MOTOR_OVERHEAT_1738664999000.mcap

   ros2 bag play fault_MOTOR_OVERHEAT_1738664999000

**Via ROS 2 service (alternative):**

.. code-block:: bash

   ros2 service call /fault_manager/get_rosbag ros2_medkit_msgs/srv/GetRosbag \
     "{fault_code: 'MOTOR_OVERHEAT'}"

Example: Production Configuration
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For production use with conservative resource usage:

.. code-block:: yaml

   # config/snapshots.yaml
   rosbag:
     enabled: true
     duration_sec: 3.0
     duration_after_sec: 0.5
     topics: "config"           # Use same topics as JSON snapshots
     lazy_start: true           # Save resources until fault detected
     max_bag_size_mb: 25
     max_total_storage_mb: 200
     auto_cleanup: true

   # Exclude high-bandwidth topics
   # exclude_topics:
   #   - /camera/image_raw
   #   - /pointcloud

Example: Debugging Configuration
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For development with maximum context:

.. code-block:: yaml

   rosbag:
     enabled: true
     duration_sec: 10.0         # 10 seconds before fault
     duration_after_sec: 2.0    # 2 seconds after
     topics: "config"
     lazy_start: false          # Always recording
     storage_path: "/var/log/ros2_medkit/rosbags"
     max_bag_size_mb: 100
     max_total_storage_mb: 1000
     auto_cleanup: false        # Keep bags for analysis

See Also
--------

- :doc:`../api/rest` - REST API reference (Bulk Data section)
- :doc:`../requirements/specs/faults` - Fault API requirements
- `Gateway README <https://github.com/selfpatch/ros2_medkit/blob/main/src/ros2_medkit_gateway/README.md>`_ - REST API reference
- `config/snapshots.yaml <https://github.com/selfpatch/ros2_medkit/blob/main/src/ros2_medkit_fault_manager/config/snapshots.yaml>`_ - Full configuration reference

Migration from Legacy Endpoints
-------------------------------

If you were using the legacy snapshot endpoints, migrate to the new SOVD-compliant API:

**Snapshots:**

.. list-table::
   :widths: 45 55
   :header-rows: 1

   * - Previous (removed)
     - Current
   * - ``GET /faults/{code}/snapshots``
     - ``GET /apps/{app}/faults/{code}`` → ``environment_data.snapshots[]``
   * - ``GET /components/{id}/faults/{code}/snapshots``
     - ``GET /components/{id}/faults/{code}`` → ``environment_data.snapshots[]``

**Rosbag Downloads:**

.. list-table::
   :widths: 45 55
   :header-rows: 1

   * - Previous (removed)
     - Current
   * - ``GET /faults/{code}/snapshots/bag``
     - ``GET /apps/{app}/bulk-data/rosbags/{id}``
   * - ``GET /components/{id}/faults/{code}/snapshots/bag``
     - ``GET /components/{id}/bulk-data/rosbags/{id}``

**Key Changes:**

1. **Snapshots inline**: No separate snapshot endpoint; data is in fault response
2. **Bulk-data pattern**: Rosbags use SOVD bulk-data with UUID identifiers
3. **Entity-scoped**: Bulk-data endpoints require entity path (e.g., ``/apps/motor``)
4. **SOVD status**: Fault response includes SOVD-compliant ``status`` object
