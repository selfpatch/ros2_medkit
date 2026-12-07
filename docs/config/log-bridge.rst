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
       ``<PREFIX>_<NODE>_<HASH>`` codes of earlier releases.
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
       disables the cooldown. Must be finite and not negative; anything else is
       refused with a warning and ``5.0`` is used, because a non-finite value
       would otherwise reach the duration the window is built from.
   * - ``heal_after_sec``
     - ``0.0``
     - Report PASSED for a fault code once its line has not been logged for this
       many seconds, so a log fault can heal. Every occurrence counts, also one
       the cooldown or the reporter's local filter holds back, so choose a value
       longer than the gap between two repeats of a problem that is still
       present. The bridge sends ``default_threshold`` PASSED events at once,
       because PASSED passes the same local filter as FAILED, and drops the
       code's cooldown so a line that returns is forwarded at once. The fault
       manager decides whether PASSED heals: see `Healing`_. ``0`` (off) never
       sends PASSED. Must be finite and not negative; anything else is refused
       with a warning and healing stays off.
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
event unless ``heal_after_sec`` is set, and stays ``CONFIRMED`` until it is
cleared. With ``heal_after_sec`` set, the bridge is a one-event reporter in both
directions: one FAILED when the line appears, one PASSED when it has stayed away.
The fault manager heals on that one PASSED only with ``healing_enabled: true``
and a ``healing_threshold`` one PASSED reaches, ``0`` with the default
``confirmation_threshold: -1``. The bringup preset sets exactly that; see
:doc:`fault-manager` (Debounce Settings). With the fault manager defaults the
PASSED events change nothing.

See Also
--------

- :doc:`fault-manager` - where the reported faults land
- :doc:`diagnostic-bridge` - the same idea for ``/diagnostics``
