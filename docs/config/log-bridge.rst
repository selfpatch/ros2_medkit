Log Bridge Configuration
========================

The ``ros2_medkit_log_bridge`` node turns ``/rosout`` messages into faults, so a
node that only ever logged a problem still shows up in the fault list without
being changed.

.. contents:: Table of Contents
   :local:
   :depth: 2

Overview
--------

The bridge subscribes to ``/rosout``, keeps the messages at or above a severity
floor, derives a fault code from the logging node and the message, and reports
it through the same ``ReportFault`` path any node would use.

Two things bound the volume. Messages at ``WARN`` pass through each node's
``FaultReporter`` local filter, which debounces on a threshold and a window;
``ERROR`` and ``FATAL`` bypass that filter, so the bridge applies its own
cooldown to those two levels instead. That cooldown is keyed by the generated
fault code together with the severity, not by the node: a repeat of the same
message is suppressed, while a different message from the same node is not, and
an ERROR is never suppressed by an earlier WARN of the same text.

Parameters
----------

.. code-block:: yaml

   log_bridge:
     ros__parameters:
       rosout_topic: "/rosout"
       severity_floor: 30          # WARN
       code_prefix: "LOG"
       readable_codes: true
       exclude_nodes: []
       include_only_nodes: []
       max_tracked_nodes: 512
       report_cooldown_sec: 5.0
       heal_after_sec: 0.0
       heal_codes: []
       exclude_medkit_stack: true
       resolve_namespaced_nodes: true

.. list-table::
   :header-rows: 1
   :widths: 30 12 58

   * - Parameter
     - Default
     - Description
   * - ``rosout_topic``
     - ``/rosout``
     - Topic the bridge subscribes to.
   * - ``severity_floor``
     - ``30`` (WARN)
     - Lowest rcutils log level that becomes a fault. Useful values are ``30``
       WARN, ``40`` ERROR and ``50`` FATAL: DEBUG and INFO never become faults
       whatever this is set to, so ``0``, ``10`` and ``20`` all behave like
       ``30``. Raise it to ``40`` on chatty or constrained targets to cut
       volume. Out of range is clamped to ``[0, 50]`` with a warning, because
       the value is narrowed to a byte and would otherwise wrap into "let
       everything through".
   * - ``code_prefix``
     - ``LOG``
     - Prefix of every generated fault code. Normalized to upper snake case and
       truncated to 32 characters, so it cannot produce a code outside the
       ``[A-Z0-9_]`` charset medkit requires. An empty result falls back to
       ``LOG``.
   * - ``readable_codes``
     - ``true``
     - Put the leading words of the message in the fault code, between the node
       and the hash: ``Failed to make progress`` from
       ``/robot3/controller_server`` becomes
       ``LOG_ROBOT3_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_<HASH>``. Whole
       words only, and only words of ASCII letters; a word with any other
       character is left out, so a message in another script gets no words.
       The words fill what the node name leaves of the 64 characters, so a long
       node name gets fewer words or none. The words are normalized like the
       message the hash is made from: numbers and lone letters are dropped,
       and letters are kept wherever they come from, so the words of a path
       (``Failed to open /home/robot/maps/warehouse.yaml`` gives
       ``FAILED_TO_OPEN_HOME_ROBOT_MAPS``) and the letters of a hex value can
       be in the code. The one difference is an apostrophe with at least two
       letters before it and a letter after it, which joins them (``can't``
       becomes ``CANT``, not ``CAN``), so messages that differ only in a
       contraction ending in one letter (``can't`` and ``can``) no longer share
       a code. ``Host A's link is down`` is not joined, so it keeps one code for
       every host.

       Because the code now holds words of the message, a fault manager
       pattern with ``*`` on both sides can match a log fault by its message:
       ``*_COMM_*`` matches ``LOG_SERIAL_DRIVER_LOST_COMM_WITH_MOTOR_CONTROLLER_<HASH>``
       (``/serial_driver`` logging ``Lost comm with motor controller``), so a
       hierarchical rule with ``mute_symptoms`` mutes it. Check such patterns,
       or anchor them (``MOTOR_COMM_*``). ``false`` gives the
       ``<PREFIX>_<NODE>_<HASH>`` code of earlier releases for a message of
       ASCII characters; a namespaced node also needs
       ``resolve_namespaced_nodes: false``. A message with a non-ASCII
       character gets a new code either way.
   * - ``exclude_nodes``
     - ``[]``
     - Node names whose logs are ignored.
   * - ``include_only_nodes``
     - ``[]``
     - When non-empty, only these nodes are considered.
   * - ``max_tracked_nodes``
     - ``512``
     - How many distinct source nodes the bridge tracks. Bounds memory when node
       names are generated. Range: 1 to 2147483647 (the value becomes an
       ``int``); either end is clamped with a warning.
   * - ``report_cooldown_sec``
     - ``5.0``
     - Minimum gap between two reports carrying the same generated fault code at
       the same severity. Applies to ``ERROR`` and ``FATAL`` only, because
       ``WARN`` is already debounced by the reporter-side local filter and
       cooling it here would starve that filter's threshold counting. ``0``
       disables the cooldown. Must be finite, not negative and at most ``1e9``
       (about 31 years, inside what a ROS duration holds); anything else is
       refused with a warning and ``5.0`` is used, because a non-finite or too
       large value would otherwise reach the duration the window is built from.
   * - ``heal_after_sec``
     - ``0.0``
     - Report one PASSED for a fault code listed in ``heal_codes`` once its line
       has not been logged for this many seconds, so a log fault can heal.
       Every occurrence counts, also one the cooldown or the reporter's local
       filter holds back, so choose a value longer than the gap between two
       repeats of a problem that is still present. ``0`` (off) never sends
       PASSED. Must be finite, not negative and at most ``1e9``; anything else
       is refused with a warning and healing stays off. See `Healing`_.
   * - ``heal_codes``
     - ``[]``
     - The fault codes that may heal: exact codes, or patterns where ``*``
       stands for any run of characters
       (``LOG_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_*``). With
       ``readable_codes`` on, a code holds the words of its line, so a pattern
       for one line keeps the node's other lines out; a node pattern such as
       ``LOG_LIDAR_DRIVER_*`` heals every line of that node, also a one-off
       ERROR. List only lines that repeat while their problem lasts: a line that goes quiet is
       not always a problem that is gone. Empty: no code heals, also with
       ``heal_after_sec`` set (the bridge warns at startup).
   * - ``exclude_medkit_stack``
     - ``true``
     - Ignore logs from medkit's own nodes, so the diagnostics stack does not
       report on itself.
   * - ``resolve_namespaced_nodes``
     - ``true``
     - Find the node of a log line in the ROS graph, so a namespaced node is
       reported as itself (``/robot1/planner_server``) and not as its namespace
       (``/robot1``). A logger name dots the namespace like a sub-logger, so the
       bridge takes the longest dotted prefix that is a node in the graph, and
       falls back to the first segment when none is. The node list is reloaded
       after a graph change or a miss, at most once per second. ``false`` keeps
       the first-segment rule and the fault codes namespaced nodes had before.

Healing
-------

A log line has no "back to normal" message, so a log fault receives no PASSED
event unless ``heal_after_sec`` is set and its code is in ``heal_codes``, and
stays ``CONFIRMED`` until it is cleared.

Only list lines that repeat while their problem lasts (Nav2's ``Failed to make
progress``, a driver's periodic timeout). A line that goes quiet is not always a
problem that is gone: an ERROR logged once (``Lost connection to lidar``, any
``RCLCPP_ERROR_ONCE``) stops while the lidar is still gone, and a node that
crashes stops logging altogether. Such codes would heal and leave the default
fault list while the problem is still there.

For a listed code the bridge sends exactly one PASSED per heal, past the
reporter's local filter, and clears the filter's counts for the code. It drops
the code's cooldown, so an ERROR or FATAL line that comes back is forwarded at
once and confirms the fault again. A WARN line that comes back goes through the
local filter again and is held until ``default_threshold`` of them come within
the window.

The fault manager heals on that one PASSED only with ``healing_enabled: true``,
``confirmation_threshold: -1`` and ``healing_threshold: 0``, as in the bringup
preset; see :doc:`fault-manager` (Debounce Settings). A repeating line can send
several FAILED (an ERROR once per cooldown, a WARN on every occurrence past the
threshold), and each moves the counter down to ``confirmation_threshold``. With
``-3`` it sits at ``-3``, and one PASSED brings it only to ``-2``, so the fault
never heals. With the fault manager defaults (``healing_enabled: false``,
``confirmation_threshold: -1``) the status stays ``CONFIRMED``, but one PASSED
still changes the fault: its counter goes from ``-1`` to ``0``, ``last_passed``
is set, and the fault manager publishes an ``UPDATED`` event, which the gateway
sends on its SSE stream.

While the reporter does not see the fault manager service (it is starting or
restarting), or drops the PASSED because ``fault_reporter.delivery.max_pending``
of its reports already wait and none of them is a repeat, the bridge keeps the code
and sends its PASSED at a later check. A FAILED reported meanwhile waits in the
reporter and is sent when the fault manager is back. A heal check never evicts the
reporter of a node that still logs.
The bridge keeps the codes it waits on in memory only: if the bridge itself
restarts, a fault whose line stopped before the restart gets no PASSED and stays
``CONFIRMED`` until it is cleared or its line comes back and goes quiet again.

See Also
--------

- :doc:`fault-manager` - where the reported faults land
- :doc:`diagnostic-bridge` - the same idea for ``/diagnostics``
