^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_log_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-22)
------------------
* **Breaking:** a fault code carries the words of the message: ``<PREFIX>_<NODE>_<WORDS>_<HASH>``, for example ``LOG_ROBOT3_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_e9897eb8`` (it was ``LOG_ROBOT3_CONTROLLER_SERVER_e9897eb8``). The hash is unchanged. Fault manager config keyed on an exact ``LOG_..._<HASH>`` code needs the new code, or set the new parameter ``readable_codes: false``: with ``resolve_namespaced_nodes: false`` too it gives the 0.7.x code of every message of ASCII characters (see the next two items). A fault already stored keeps its old code. A ``*`` pattern on both sides can now match the words, so check patterns such as ``*_COMM_*`` (`#915 <https://github.com/selfpatch/ros2_medkit/pull/915>`_)
* **Breaking:** the bridge finds a node in the ROS graph (``resolve_namespaced_nodes``, default ``true``). A log line of a namespaced node gets the node's FQN as ``source_id``, for example ``/robot1/planner_server``. Before, it got the namespace (``/robot1``). The code moves from ``LOG_ROBOT1_<HASH>`` to ``LOG_ROBOT1_PLANNER_SERVER_<HASH>``. Same-named nodes in different namespaces get their own codes and the fault lands on the node's entity. Nodes in the root namespace keep their codes. Set ``resolve_namespaced_nodes: false`` for the old rule (`#884 <https://github.com/selfpatch/ros2_medkit/pull/884>`_)
* **Breaking:** a message with a character outside ASCII keeps it in the template that the hash is built from, so words in any writing system, and symbols such as ``°`` and ``µ``, count. Before, a message in Japanese, Arabic or Cyrillic normalized to an empty template and every such message of one node got one code. Messages of ASCII only keep their codes. A message with a non-ASCII character gets a new code, also with ``readable_codes: false``. **Upgrade:** no parameter gives these codes back. Fault manager config keyed on the code of such a message needs the new code (`#883 <https://github.com/selfpatch/ros2_medkit/pull/883>`_)
* New parameters ``heal_after_sec`` (default 0, off) and ``heal_codes`` (exact codes or patterns with ``*``). Once a listed code has not been logged for ``heal_after_sec`` seconds, the bridge reports one PASSED for it. A fault manager with ``healing_enabled: true`` and a ``healing_threshold`` that one PASSED reaches then heals the fault. Setting only one of the two logs a warning. A value that is not finite, is negative or is above 1e9 keeps healing off (`#916 <https://github.com/selfpatch/ros2_medkit/pull/916>`_)
* ``report_cooldown_sec`` above 1e9 falls back to 5.0 with a warning (`#916 <https://github.com/selfpatch/ros2_medkit/pull/916>`_)
* ``package.xml`` declares ``ament_index_python``, ``launch`` and ``launch_ros`` as ``exec_depend``. The launch file of the package uses them (`#979 <https://github.com/selfpatch/ros2_medkit/pull/979>`_)
* Contributors: @ahmedsleem109, @bburda

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* No changes. Version aligned with the rest of the stack

0.7.0 (2026-08-27)
------------------
* Two parameters were being swallowed. ``max_tracked_nodes`` was clamped into range with nothing written to the log, so a configuration file and the running process could disagree in silence. ``report_cooldown_sec`` was worse: the range check was written so that NaN passed it, then passed the "non-positive disables the cooldown" test, and reached ``Duration::from_seconds``, where the conversion is undefined - after which the cooldown window suppressed either every ERROR report or none, with no way to tell which from outside. Both are now validated with a positive, finite range test, and both configuration rows describe what the code does (`#607 <https://github.com/selfpatch/ros2_medkit/pull/607>`_)
* Integer parameters are read as the int64 a ROS parameter actually holds and clamped in that domain before narrowing, so an out-of-range ``severity_floor`` or ``max_tracked_nodes`` can no longer wrap back into the legal band and pass its own range check (`#607 <https://github.com/selfpatch/ros2_medkit/pull/607>`_)
* Build and test only: the package is instrumented for coverage (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_), every integration launch test runs on its own DDS domain taken at run time (`#551 <https://github.com/selfpatch/ros2_medkit/pull/551>`_, `#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_), and the log-bridge integration test waits for ``/rosout`` discovery before emitting its first line instead of racing it
* Contributors: @bburda

0.6.0 (2026-06-22)
------------------
* Initial release: promote ``/rosout`` log entries (WARN/ERROR/FATAL) to
  FaultManager faults, attributed to the originating node via a per-source
  FaultReporter, with auto-generated stable fault codes (`#422 <https://github.com/selfpatch/ros2_medkit/pull/422>`_)
* Ships a default configuration so the bridge starts out of the box (`#449 <https://github.com/selfpatch/ros2_medkit/pull/449>`_)
* Skips the medkit stack's own nodes by default, matching on the raw logger name (`#460 <https://github.com/selfpatch/ros2_medkit/pull/460>`_)
* Contributors: @mfaferek93
