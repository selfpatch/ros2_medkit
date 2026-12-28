==================================
ros2_medkit_husarion_ugv
==================================

Design notes and reference for the Husarion UGV gateway plugin.

``ros2_medkit_husarion_ugv`` is a gateway plugin for Medkit that shows a Husarion UGV (Panther, Lynx) as SOVD
components with data and faults. It reads only the topics that the Husarion
driver (``husarion_ugv_ros``, branch ``ros2``) already publishes. Nothing changes on
the robot.

Source references are to husarion_ugv_ros branch ``ros2`` at 559e784.

Why a plugin and not ``/diagnostics``: the driver folds every flag of every motor
driver into one ``/diagnostics`` status named "system errors"
(``husarion_ugv_hardware_interfaces/src/robot_system/panther_system.cpp:162-194``).
The structured topic keeps the driver, the flag and the channel apart.

What it reports
===============

Each problem below becomes a Medkit fault with its own code, listed under the
component that has the problem, for example
``GET /api/v1/components/husarion_ugv_front_driver/faults``. ``<DRIVER>`` is ``FRONT`` or ``REAR``
on a Panther and ``DEFAULT`` on a Lynx. Severities are the defaults; the
:ref:`default catalogue <husarion-default-catalogue>` changes them.

Motor driver (one per driver):

.. csv-table::
   :header: "Fault code", "What happened", "Severity"
   :widths: auto

   "``<DRIVER>_DRIVER_OVERHEAT``", "the driver is too hot", "error"
   "``<DRIVER>_DRIVER_OVERVOLTAGE``, ``<DRIVER>_DRIVER_UNDERVOLTAGE``", "the supply voltage of the driver is too high or too low", "error"
   "``<DRIVER>_DRIVER_SHORT_CIRCUIT``", "short circuit at the driver output", "critical"
   "``<DRIVER>_DRIVER_MOSFET_FAILURE``", "a power transistor of the driver failed", "critical"
   "``<DRIVER>_DRIVER_MOTOR_OR_SENSOR_SETUP_FAULT``", "the driver reports a motor or sensor setup fault", "error"
   "``<DRIVER>_DRIVER_DEFAULT_CONFIG_LOADED_AT_STARTUP``", "the driver started with its default configuration", "warn"
   "``<DRIVER>_DRIVER_ENCODER_DISCONNECTED``", "a motor encoder is not connected", "error"
   "``<DRIVER>_DRIVER_LOOP_ERROR``", "the driver script reports a control loop error", "error"
   "``<DRIVER>_DRIVER_AMP_LIMITER``", "the driver limits the motor current", "warn"
   "``<DRIVER>_DRIVER_CH<n>_MOTOR_STALL``", "the motor on channel 1 or 2 is stalled", "error"
   "``<DRIVER>_DRIVER_CH<n>_LOOP_ERROR``", "control loop error on channel 1 or 2", "error"
   "``<DRIVER>_DRIVER_CH<n>_AMPS_LIMIT_ACTIVE``, ``<DRIVER>_DRIVER_CH<n>_AMPS_TRIGGER_ACTIVATED``", "the current on channel 1 or 2 hit its limit or its trigger", "warn"
   "``<DRIVER>_DRIVER_CAN_ERROR``", "CAN communication with the driver failed", "error"
   "``<DRIVER>_DRIVER_HEARTBEAT_TIMEOUT``", "the driver stopped sending its heartbeat", "error"
   "``<DRIVER>_DRIVER_MOTOR_STATES_DATA_TIMED_OUT``, ``<DRIVER>_DRIVER_DRIVER_STATE_DATA_TIMED_OUT``", "the computer stopped getting motor or driver data from the driver", "error"
   "``<DRIVER>_DRIVER_STATE_MISSING``", "a driver the model expects is not in the driver state messages for ``stale_timeout_ms`` while messages arrive", "error"

Platform:

.. csv-table::
   :header: "Fault code", "What happened", "Severity"
   :widths: auto

   "``PLATFORM_WRITE_PDO_CMDS_ERROR``", "sending commands to the drivers over CANopen failed", "error"
   "``PLATFORM_READ_PDO_MOTOR_STATES_ERROR``, ``PLATFORM_READ_PDO_DRIVER_STATE_ERROR``", "reading motor or driver state over CANopen failed", "error"
   "``PLATFORM_DRIVER_STATE_STALE``", "no driver state from the Husarion driver for ``stale_timeout_ms``: the driver is down or stuck", "error"

Battery:

.. csv-table::
   :header: "Fault code", "What happened", "Severity"
   :widths: auto

   "``BATTERY_DEAD``", "the battery reports itself dead", "critical"
   "``BATTERY_OVERHEAT``, ``BATTERY_COLD``, ``BATTERY_OVERVOLTAGE``", "the battery is too hot, too cold or over voltage", "error"
   "``BATTERY_UNSPEC_FAILURE``, ``BATTERY_WATCHDOG_TIMER_EXPIRE``, ``BATTERY_SAFETY_TIMER_EXPIRE``", "the battery reports a failure or an expired charge timer", "error"
   "``BATTERY_STATE_STALE``", "no ``battery/battery_status`` message for ``stale_timeout_ms``", "error"

Computer:

.. csv-table::
   :header: "Fault code", "What happened", "Severity"
   :widths: auto

   "``COMPUTER_STATUS_STALE``", "no ``system_status`` message for ``stale_timeout_ms``", "error"

A fault appears when the robot reports the problem and heals when the problem is
gone, if the fault manager has healing on. If an operator acknowledges a fault
while the problem is still there, it comes back. E-stop, the safety stop and the
limit switches stay data: they show the state the robot is in. Voltages,
currents, temperatures, battery charge, the e-stop, IO and the CPU, RAM and disk
use of the robot computer are data of the components (see `Data`_).

Entity tree
===========

Ids come from ``robot_id`` (default ``husarion_ugv``).

.. csv-table::
   :header: "Component", "Id", "Holds"
   :widths: auto

   "Platform", "``<robot_id>``", "e-stop, io state, counters of the plugin"
   "Motor driver", "``<robot_id>_<driver>_driver``", "voltage, current, temperatures, flag sets"
   "Battery", "``<robot_id>_battery``", "battery and charging status"
   "Computer", "``<robot_id>_computer``", "``system_status``"

The driver set follows ``model``:

- ``panther``: ``front``, ``rear``
  (``husarion_ugv_hardware_interfaces/src/robot_system/panther_system.cpp:35``).
- ``lynx``: ``default``
  (``husarion_ugv_hardware_interfaces/src/robot_system/lynx_system.cpp:34``;
  the name string is ``"default"``, ``.../robot_driver/driver.hpp:58``).

The tree exists before the first message, so a client sees the robot when the
driver is down. A message with a driver name outside the set creates no entity.
It is counted (``unknown_driver_messages``), listed (``unknown_driver_names``) and
logged once per name.

Topics
======

Names are relative to ``namespace`` (default empty, the driver's defaults).

.. csv-table::
   :header: "Topic", "Type", "QoS of the driver", "Rate", "Source"
   :widths: auto

   "``hardware/robot_driver_state``", "``husarion_ugv_msgs/RobotDriverState``", "KeepLast 5", "20 Hz (``driver_states_update_frequency``)", "``system_ros_interface.cpp:86``, ``husarion_ugv_description/urdf/panther/panther_macro.urdf.xacro:96``, ``.../lynx/lynx_macro.urdf.xacro:95``, ``ugv_system.cpp:251-260``"
   "``hardware/io_state``", "``husarion_ugv_msgs/IOState``", "transient_local, reliable", "on change", "``system_ros_interface.cpp:92``"
   "``hardware/e_stop``", "``std_msgs/Bool``", "transient_local, reliable", "on change", "``system_ros_interface.cpp:97``, ``ugv_system.cpp:522``"
   "``battery/battery_status``", "``sensor_msgs/BatteryState``", "KeepLast 5", "10 Hz", "``battery_publisher/single_battery_publisher.cpp:39``, ``dual_battery_publisher.cpp:43``, ``battery_driver_node.cpp:51``"
   "``battery/charging_status``", "``husarion_ugv_msgs/ChargingStatus``", "KeepLast 5", "10 Hz", "``single_battery_publisher.cpp:41``, ``battery_driver_node.cpp:51``"
   "``system_status``", "``husarion_ugv_msgs/SystemStatus``", "KeepLast 10", "5 Hz (``publish_frequency``)", "``husarion_ugv_diagnostics/src/system_monitor_node.cpp:47-52``, ``config/system_monitor.yaml:8``"

The plugin receives ``hardware/io_state`` and ``hardware/e_stop`` published before it
started, because it subscribes with the same latched QoS.

Faults
======

The plugin reports like any Medkit reporter: the current state of every
catalogued flag, through one ``FaultReporter`` per component
(``ros2_medkit_fault_reporter``). Every ``report_interval_ms`` and at once when a flag
changes it sends FAILED (catalogue severity) for each flag that is true and PASSED
for each that is false. Flags set to ``none`` are never reported. A check of a source sends
only what it has evidence for (see `Staleness`_), and the ``BATTERY_<HEALTH>`` flags are silent
while the battery health is ``UNKNOWN``. Debounce,
confirmation, healing, deduplication and the acknowledge cycle belong to the
fault manager; delivery retries and local filtering belong to the reporter. The
fault code carries the driver (``FRONT_DRIVER_OVERHEAT``), because the fault manager
keeps one record per code unless the code is set ``per_source``. ``source_id`` is the id of the component that failed, so
a fault is listed under ``GET /api/v1/components/{id}/faults`` of that component.

A flag that changes is reported at once, at most once per flag and report
interval, and the plugin writes at most one INFO line for it per interval. A
flag that changes faster than that is reported with its latest state at the next
interval, so a flip back inside the interval is reported then if it still holds.
A flag that rises reaches the fault manager without a resend while the fault manager's
storage keeps up: with SQLite storage it writes each FAILED report to disk before it
answers, so a slow disk delays the reports, and the reporter's resends add more writes.
Cached flags of a source that is stale are not reported (see `Staleness`_).

Report load
-----------

Measured at the ``/fault_manager/report_fault`` service with a counting relay
(``test/sim/report_relay.py``), Panther, 20 Hz, ``report_interval_ms`` 1000, all flags false. The
suite checks three facts:

- The plugin reports exactly the codes of the tables of this page, expanded for ``FRONT`` and
  ``REAR`` and channels 1 and 2. They are the codes of the flag catalogue and the codes of the
  checks of the sources (``PLATFORM_DRIVER_STATE_STALE``, ``BATTERY_STATE_STALE``,
  ``COMPUTER_STATUS_STALE``, ``FRONT_DRIVER_STATE_MISSING``, ``REAR_DRIVER_STATE_MISSING``).
- Every code gets the same number of reporter calls, one per interval.
- The reporter's local filter (``fault_reporter.local_filtering``, default threshold 3 reports in a
  10 s window) holds back exactly two PASSED calls of each code: the first two reports. The third
  and every later report reach the service. The suite checks PASSED only, because all flags are false.
  The fault reporter documents the same rule for every report below ``bypass_severity`` (default 2:
  "ERROR and CRITICAL bypass filtering", threshold "Reports needed before forwarding"), so WARN and
  INFO FAILED events are held back alike; the suite does not check that.

Every total below is arithmetic on these facts and the code count of the run, 59 codes (54 codes of
the flag catalogue and the 5 of the source checks). The plugin makes 59 reporter calls per interval.
No request reaches the service in the first interval. After four intervals the plugin has made
4 calls per code and the service has received 2 requests per code: 118 requests. In steady state one
request per code per interval arrives: 590 requests for 590 calls over ten intervals.
A held ERROR or CRITICAL flag adds one request per interval from the first
report. The plugin's own count (``fault_report_counts``) is the reporter calls, not
the requests. The filter's 10 s window is why ``report_interval_ms`` stops at 3000.

Fault manager settings
----------------------

The fault manager configuration decides the rest:

- ``healing_enabled: true``: delivered PASSED events heal a fault. The number is
  ``healing_threshold`` minus the counter the fault confirmed at
  (``docs/config/fault-manager.rst``): with ``confirmation_threshold``
  -1 and ``healing_threshold`` 3 it is four delivered PASSED, and the
  reporter's local filter holds back the first two calls of a code that was not
  reporting. With the default (``healing_enabled: false``) the fault stays
  ``CONFIRMED`` after the flag falls, until an operator acknowledges it.
- ``confirmation_threshold`` default ``-1``: one FAILED confirms. With ``-3`` the fault
  confirms after three FAILED reports.

A restart of the gateway, of the fault manager or an acknowledgement does not
lose a fault: the state of a flag is reported again within one interval. A check of a source
reports again only with evidence (see `Staleness`_). The fault manager
keeps one occurrence while a fault stays active: ``occurrence_count`` grows only
when a FAILED arrives for a ``CLEARED`` fault (``ros2_medkit_fault_manager/src/fault_storage.cpp:160-175`` for the reactivation,
``:208-212`` for the same-occurrence case). After HEALED, a new rise moves
``last_occurred`` past ``last_passed``, as the same occurrence. The status is
``CONFIRMED`` again when the counter has fallen from ``healing_threshold`` to ``confirmation_threshold``.
With ``healing_threshold`` 3 and ``confirmation_threshold`` -1 that takes four delivered FAILED: 3 to 4
report intervals for an ERROR flag, and a rise shorter than that stays ``HEALED``. A CRITICAL flag
confirms at its first delivered FAILED. A WARN or INFO flag first passes the reporter's filter described above. ``DELETE /api/v1/components/{id}/faults/{code}`` acknowledges a fault; if the flag is
still true, the next report brings it back as occurrence 2.

.. _husarion-default-catalogue:

Default catalogue
-----------------

Severity per flag. Override per flag in the plugin configuration
(``catalogue.<group>.<flag>``), no rebuild needed. ``none`` keeps the flag as data
only.

The fault manager keeps the highest severity a fault code ever had: a report
with a lower severity does not lower it, also after the fault was acknowledged
(``max(existing, new)`` in ``sqlite_fault_storage.cpp`` and in the in-memory
``fault_storage.cpp``). By default neither storage has a path that lowers it. A severity
lowered in the catalogue therefore applies only to codes the fault manager has
not recorded yet; a fresh database (in-memory storage after a restart, or a
removed database file) starts over. With ``reset_severity_on_recurrence: true``
on the fault manager, a recorded code takes the lowered severity the next time
its fault comes back after a clear or a heal.

.. csv-table::
   :header: "Group", "Flag", "Default"
   :widths: auto

   "``fault_flag``", "``overheat``, ``overvoltage``, ``undervoltage``, ``motor_or_sensor_setup_fault``", "error"
   "``fault_flag``", "``short_circuit``, ``mosfet_failure``", "critical"
   "``fault_flag``", "``default_config_loaded_at_startup``", "warn"
   "``fault_flag``", "``emergency_stop``", "none"
   "``script_flag``", "``loop_error``, ``encoder_disconnected``", "error"
   "``script_flag``", "``amp_limiter``", "warn"
   "``runtime_error`` (per channel, code ``<DRIVER>_DRIVER_CH<n>_<FLAG>``)", "``motor_stall``, ``loop_error``", "error"
   "``runtime_error``", "``amps_limit_active``, ``amps_trigger_activated``", "warn"
   "``runtime_error``", "``safety_stop_active``, ``forward_limit_triggered``, ``reverse_limit_triggered``", "none"
   "``driver``", "``motor_states_data_timed_out``, ``driver_state_data_timed_out``, ``can_error``, ``heartbeat_timeout``", "error"
   "``platform`` (code ``PLATFORM_<FLAG>``)", "``write_pdo_cmds_error``, ``read_pdo_motor_states_error``, ``read_pdo_driver_state_error``", "error"
   "``platform``", "``driver_state_stale`` (code ``PLATFORM_DRIVER_STATE_STALE``)", "error"
   "``driver`` (code ``<DRIVER>_DRIVER_STATE_MISSING``)", "``state_missing``", "error"
   "``battery`` (code ``BATTERY_STATE_STALE``)", "``state_stale``", "error"
   "``computer`` (code ``COMPUTER_STATUS_STALE``)", "``status_stale``", "error"
   "``battery`` (code ``BATTERY_<HEALTH>``)", "``overheat``, ``overvoltage``, ``unspec_failure``, ``cold``, ``watchdog_timer_expire``, ``safety_timer_expire``", "error"
   "``battery``", "``dead``", "critical"

The aggregate ``error`` field of ``RobotDriverState`` is not a fault: it is the OR of
the others. Battery health ``GOOD`` and ``UNKNOWN`` raise nothing, and ``UNKNOWN`` clears nothing
(see `Staleness`_).

Staleness
---------

When no ``hardware/robot_driver_state`` message arrives for
``stale_timeout_ms``, the plugin raises ``PLATFORM_DRIVER_STATE_STALE`` on the
platform. ``battery/battery_status`` and ``system_status`` have the same check, with
``BATTERY_STATE_STALE`` on the battery and ``COMPUTER_STATUS_STALE`` on the computer. When no
message ever came, the time counts from the start of the plugin and a grace of
5000 ms is added, so the subscription can match a publisher that is already
running. The check runs every P ms, with P = ``clamp(stale_timeout_ms / 4, 50, 500)``: a stale
source is noticed at most ``stale_timeout_ms`` plus P ms after its last message (plus the grace when
no message ever came). The next message
heals it. ``stale_timeout_ms`` has to be longer than the period of the slowest source:
``system_status`` comes at 5 Hz, so a timeout of 200 ms or less makes
``COMPUTER_STATUS_STALE`` flap.

A check of a source reports nothing before it has evidence. ``PLATFORM_DRIVER_STATE_STALE``,
``BATTERY_STATE_STALE`` and ``COMPUTER_STATUS_STALE`` send PASSED from the first message of their
source and FAILED when the grace and the timeout ran out; ``<DRIVER>_DRIVER_STATE_MISSING`` sends
PASSED from the first message that has the driver in it. A restart of the gateway while a source is
down or a driver is missing therefore heals no fault: the fault stays as it was until the check
reports FAILED again.

The battery node publishes health ``UNKNOWN`` when it reads nothing. That is no reading: the
``BATTERY_<HEALTH>`` flags keep their state and are not reported, neither PASSED nor FAILED, and the data
items keep updating. The next known health ends it: ``GOOD`` sends PASSED, a fault health sends FAILED.

While a source is stale, the plugin does not report the flags it cached from it: the
stale fault is the one signal, and an acknowledged fault does not come back with
the old state. The first message of a source that came back ends the suppression of its flags.
That message does not send a flag whose state did not change. A flag is sent at most once per
report interval, also through an outage: when its edge went out, the report tick that ends that
interval does not send it again. Every report tick, silenced or not, ends the interval of every flag.
So the first report tick after the message sends a flag that is still true, at most
``report_interval_ms`` after the message, when a report tick ran while the source was stale or no edge
of that flag went out in the interval in which the source came back. When the source came back before
any report tick ran after the edge of the flag, that tick only ends the interval and the next tick
sends the flag: within two ``report_interval_ms`` after the message. The same bounds hold for
``<DRIVER>_DRIVER_STATE_MISSING``, which only a stale driver topic silences. The flags of a driver
that was missing follow once the stale check has seen the driver in the messages, so these bounds
count from at most P (see above) after its first message.

A driver the model expects that is not in the driver state messages for
``stale_timeout_ms`` while messages arrive gets ``<DRIVER>_DRIVER_STATE_MISSING`` on its
component: a Lynx with ``model`` left at ``panther`` (front and rear are missing), or a
Panther whose rear driver drops out. Its cached flags are not reported while it is
missing. When the whole topic is stale, ``PLATFORM_DRIVER_STATE_STALE`` speaks for all drivers.
Every driver state message decides which drivers are missing before any report tick: a driver that
is absent from it and was last seen longer than ``stale_timeout_ms`` ago is missing, and nothing it
had before the gap is reported.

Data
====

``GET /api/v1/components/{id}/data`` lists every item of the component; an item with no
message yet has ``"status": "no data yet"`` and no value.
``GET /api/v1/components/{id}/data/{item}`` answers ``{id, name, category, writable, unit, data}``, where ``unit`` is
present only when the item has a unit: the
value is ``data`` here and ``value`` on the items of the list. Of an item with no message yet it answers 503 with a message
saying there is no data yet. A value is never a default zero.

An item that has a value carries the receive time of the message it came from in
``"x-medkit": {"received_at": "<ISO 8601 UTC>"}``, on a single read and on the list item.
The time stops moving when the source stops, so a client can tell an old value from a
current one.

Every item has an ``id``, which clients address, and a readable ``name``.

.. csv-table::
   :header: "Component", "id: name"
   :widths: auto

   "driver", "``voltage``: Voltage, ``current``: Current, ``temperature``: Temperature, ``heatsink_temperature``: Heatsink temperature, ``fault_flag``: Fault flags, ``script_flag``: Script flags, ``channel_1_motor_runtime_error``: Channel 1 runtime errors, ``channel_2_motor_runtime_error``: Channel 2 runtime errors, ``motor_states_data_timed_out``: Motor states data timed out, ``driver_state_data_timed_out``: Driver state data timed out, ``can_error``: CAN error, ``heartbeat_timeout``: Heartbeat timeout"
   "battery", "``voltage``: Voltage, ``current``: Current, ``temperature``: Temperature, ``charge``: Charge, ``percentage``: Percentage, ``power_supply_status``: Power supply status, ``power_supply_health``: Power supply health, ``present``: Present, ``charging``: Charging, ``charging_current``: Charging current, ``current_battery_1``: Battery 1 current, ``current_battery_2``: Battery 2 current, ``charger_type``: Charger type"
   "computer", "``cpu_percent``: CPU usage per core, ``cpu_temp``: CPU temperature, ``avg_load_percent``: Average load, ``ram_usage_percent``: RAM usage, ``disc_usage_percent``: Disc usage"
   "platform", "``e_stop``: E-stop, ``aux_power``: Auxiliary power, ``charger_connected``: Charger connected, ``charger_enabled``: Charger enabled, ``digital_power``: Digital power, ``fan``: Fan, ``led_control``: LED control, ``motor_on``: Motor on, ``power_button``: Power button, ``error``: Error, ``write_pdo_cmds_error``: Write PDO commands error, ``read_pdo_motor_states_error``: Read PDO motor states error, ``read_pdo_driver_state_error``: Read PDO driver state error, ``driver_state_messages``: Driver state messages, ``unknown_driver_messages``: Unknown driver messages, ``unknown_driver_names``: Unknown driver names, ``fault_report_counts``: Fault report counts"

The platform items ``aux_power`` to ``power_button`` are the fields of ``io_state``.
``fault_report_counts`` holds the number of ``report()`` calls per fault code.

E-stop trigger and reset are services of the Husarion node and map to SOVD
operations through runtime discovery. The plugin adds no operation.

Configuration
=============

The gateway needs ``plugins: ["husarion"]`` and ``plugins.husarion.path``, the path of
the plugin library. Every other key under ``plugins.husarion.`` is optional (see
``config/example_params.yaml``):

.. csv-table::
   :header: "Key", "Default", "Range"
   :widths: auto

   "``robot_id``", "``husarion_ugv``", "letters, digits, underscore; at most 243 characters for ``panther``, 241 for ``lynx``, so that every entity id stays within the gateway's 256"
   "``model``", "``panther``", "``panther``, ``lynx``"
   "``namespace``", "empty", "ROS namespace of the driver: names of letters, digits, underscore (not starting with a digit) separated by ``/``"
   "``stale_timeout_ms``", "``2000``", "integer, 100 to 3600000"
   "``report_interval_ms``", "``1000``", "integer, 100 to 3000"
   "``catalogue.<group>.<flag>``", "see the catalogue", "``critical``, ``error``, ``warn``, ``info``, ``none``"

An unknown key, an unknown catalogue group or flag, or an invalid value makes the
plugin refuse to configure. The error names the key, and the plugin publishes no
entity.

One Medkit fault manager serves one robot: the fault codes carry the driver but no
robot id, so two robots on one fault manager share the records of ``FRONT_DRIVER_OVERHEAT``
and the PASSED of one heals the fault of the other. Run one gateway and one fault manager
per robot.

Virtual UGV
===========

``test/sim/virtual_ugv.py`` publishes the six topics above with the driver's
types, QoS and rates. It runs as its own process:

.. code-block:: bash

   python3 src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/test/sim/virtual_ugv.py --model panther --rate 20 --namespace "" \
     --ctl-dir /tmp/ugv_ctl --state '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'

.. csv-table::
   :header: "Option", "Meaning"
   :widths: auto

   "``--model panther\|lynx``", "driver names: front and rear, or default"
   "``--rate``", "``robot_driver_state`` rate in Hz (default 20)"
   "``--namespace``", "topic prefix, empty = the driver's defaults"
   "``--state``", "JSON merge patch applied before the first message; a number for a float field may be written as an integer"
   "``--ctl-dir``", "each ``*.json`` file dropped there is claimed by a rename, applied as a merge patch once, and deleted (a client withdraws a patch by renaming it first; while a file ``hold`` exists a claimed patch stays unapplied and the file ``held`` appears, a test-only hook); the file ``latched_published`` appears once the latched topics are published"

Merge patch keys: ``drivers.<name>.{voltage,current,temperature,heatsink_temperature}``,
``drivers.<name>.{fault_flag,script_flag,channel_1_motor_runtime_error,channel_2_motor_runtime_error}.<flag>``,
``drivers.<name>.{can_error,heartbeat_timeout,...}``, ``platform.<error flag>``,
``battery.*``, ``charging.*``, ``system.*``, ``io.<pin>``, ``e_stop``,
``publish.{driver_state,battery,charging,system,e_stop}`` (false stops the topic and true starts it again; a patch applied
while the publisher runs switches the topic, as ``--state`` does at start),
``flap`` (a list of paths such as ``drivers.front.fault_flag.overvoltage``: those booleans flip on
every driver state message).
``null`` removes a key; a driver name outside the model adds an unknown driver. A
patch that would leave out a key the publisher needs (``e_stop``, or any of
``drivers``, ``platform``, ``battery``, ``charging``, ``system``, ``io``, ``publish`` as an object)
is refused with an error in the log and changes nothing.

The example ``examples/husarion_ugv/`` runs the virtual UGV next to Husarion's Gazebo
simulation. It reads a Panther or a Lynx with this plugin and raises its driver and platform faults
with ``inject.sh``.

Integration tests
=================

.. code-block:: bash

   src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/docker/run_integration_tests.sh
   HUSARION_IT_DISTRO=humble src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/docker/run_integration_tests.sh

The script builds the gateway, the fault manager and the plugin from the repository tree
into one image. Each scenario runs the real gateway with the plugin and the real fault manager in
a container, with the virtual UGV as a separate process, and asserts over HTTP.
``HUSARION_IT_STAGES="1 3"`` runs some stages (``12i`` is the idle part of stage 12), ``HUSARION_IT_KEEP_GOING=1`` records
failures and carries on.

The count of reports is the plugin's own count of ``report()`` calls per code and
state, in the ``fault_report_counts`` data item of the platform component. The
tests read it over HTTP: a held flag is reported once per interval, the mean
period matches ``report_interval_ms`` at 100, 500 and 2000 ms, and a 20 Hz stream
does not raise it. ``HUSARION_IT_MUTATE=per_message`` builds a plugin that reports
on every message; those checks turn red on it.
