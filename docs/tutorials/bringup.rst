Single-command bringup
=======================

``bringup.launch.py`` starts the full local medkit stack - the gateway, the
fault_manager, and the generic fault bridges - as one process group, with no
manual topic/service wiring. It ships a shared params file that turns on the
headline value the conservative per-node defaults leave off (fault healing and
crash-safe black-box rosbag capture).

Install
-------

Build the workspace (the gateway brings the fault_manager and bridges in as
runtime dependencies):

.. code-block:: bash

   colcon build --packages-up-to ros2_medkit_gateway
   source install/setup.bash

Run
---

One command starts the whole stack:

.. code-block:: bash

   ros2 launch ros2_medkit_gateway bringup.launch.py

The gateway serves its REST API on ``http://127.0.0.1:8080`` by default. Common
launch arguments:

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Argument
     - Default
     - Description
   * - ``params_file``
     - ``config/bringup_params.yaml``
     - Parameter file applied to the fault_manager (healing + black-box rosbag).
       Point this at your own file to override. The bridges run with their own
       configs; tune those via their launch args.
   * - ``gateway_config_file``
     - ``config_file`` if given, else ``config/gateway_params.yaml``
     - Parameter file applied to the gateway, over its defaults (plugins and
       their settings, for example). One file can hold a ``fault_manager`` and
       a ``ros2_medkit_gateway`` section and be passed as both
       ``params_file`` and ``gateway_config_file``. With a file other than the
       shipped one, the default ``cors_allowed_origins`` is not applied: the
       file's ``cors.allowed_origins`` is, and without it CORS is off (pass
       ``cors_allowed_origins`` to set it). The launch file always sets
       ``server.host``, ``server.port``, ``refresh_interval_ms`` (30000) and
       ``server.allow_unauthenticated_remote`` from its arguments, over the same
       keys in the file (unless the file's section comes after a ``/**``
       section; see :doc:`plugin-system`, "Loading the plugin").
   * - ``server_host``
     - ``127.0.0.1``
     - Host to bind the gateway REST server (use ``0.0.0.0`` to expose it; see
       ``allow_unauthenticated_remote``).
   * - ``allow_unauthenticated_remote``
     - ``false``
     - Let the gateway bind a non-loopback ``server_host`` with authentication
       off. Without it, and without ``MEDKIT_JWT_SECRET``, such a gateway
       refuses to start.
   * - ``server_port``
     - ``8080``
     - Gateway REST API port.
   * - ``cors_allowed_origins``
     - ``http://localhost:3000,http://localhost:5173``
     - Comma-separated browser origins allowed to call the gateway. Each must
       match exactly (``http://127.0.0.1:3000`` is not ``http://localhost:3000``).
       A value replaces the defaults; empty disables CORS.
   * - ``enable_fault_manager``
     - ``true``
     - Start the fault_manager node.
   * - ``enable_log_bridge``
     - ``true``
     - Start the log_bridge (``/rosout`` -> faults).
   * - ``enable_action_status_bridge``
     - ``true``
     - Start the action_status_bridge (aborted action goals -> faults).
   * - ``enable_diagnostic_bridge``
     - ``false``
     - Start the diagnostic_bridge (``/diagnostics`` -> faults). Opt-in, for
       legacy ``diagnostic_updater`` publishers.

.. note::

   The launch ends when the gateway exits, with a non-zero exit code when the
   gateway failed (for example, when it refuses a non-loopback ``server_host``
   without authentication).

.. note::

   In a container without ``--network host``, ``127.0.0.1`` is the container's
   own loopback: the published port answers with ``Connection reset by peer``
   or an empty reply. Run ``bringup.launch.py server_host:=0.0.0.0 allow_unauthenticated_remote:=true``
   and publish the port as ``-p 127.0.0.1:8080:8080`` to keep the API (no authentication by
   default) off the LAN.

Verify
------

Induce a fault and see it surface through the gateway with a black-box bag, with
no further wiring. Report a fault against any node on your stack:

.. code-block:: bash

   ros2 service call /fault_manager/report_fault ros2_medkit_msgs/srv/ReportFault \
     "{fault_code: 'DEMO_FAULT', event_type: 0, severity: 2, description: 'bringup test', source_id: '/your_node'}"

Then query the gateway and the black-box:

.. code-block:: bash

   # The fault is visible via the gateway REST API
   curl http://127.0.0.1:8080/api/v1/faults

   # A non-empty black-box bag was captured at confirmation
   ros2 service call /fault_manager/get_rosbag ros2_medkit_msgs/srv/GetRosbag \
     "{fault_code: 'DEMO_FAULT'}"

With ``healing_enabled`` on, a recovery signal (e.g. an action transitioning to
SUCCEEDED) clears the fault automatically. A log line has no recovery signal, so
a ``LOG_*`` fault does not auto-clear by default. To heal one, set the log
bridge's ``heal_after_sec`` and list its code in ``heal_codes``: the bridge
reports one PASSED once the line has not been logged for that long, and this
preset's fault manager settings heal the fault on it. List only lines that
repeat while their problem lasts; see :doc:`../config/log-bridge` (Healing).

Bringup starts the log bridge with its installed ``config/log_bridge.yaml``
only: ``log_bridge.launch.py`` takes no parameters file, and the bridge reads
its parameters once at startup, so ``ros2 param set`` changes nothing. To set
the two parameters, turn the bridge off in bringup and start it yourself with
the installed file plus your values:

.. code-block:: bash

   ros2 launch ros2_medkit_gateway bringup.launch.py enable_log_bridge:=false

   # in a second terminal
   ros2 run ros2_medkit_log_bridge log_bridge_node --ros-args \
     -r __node:=log_bridge \
     --params-file $(ros2 pkg prefix ros2_medkit_log_bridge)/share/ros2_medkit_log_bridge/config/log_bridge.yaml \
     -p heal_after_sec:=30.0 \
     -p "heal_codes:=['LOG_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_*']"

Editing the installed ``log_bridge.yaml`` works too, but a rebuild or a package
update overwrites it.

Bridge runtime cost and tuning
------------------------------

The bridges are the first thing this bringup starts by default, so size them for
your stack. Each bridge has ``include_only_*`` / ``exclude_*`` filters to scope
what it watches, and these knobs for cost:

- **log_bridge** subscribes ``/rosout`` and processes every log line, so its cost
  scales with log volume. Keep ``severity_floor`` at WARN (30) by default; raise
  it to ERROR (40) on chatty stacks. ``report_cooldown_sec`` already bounds
  ERROR/FATAL floods.
- **action_status_bridge** rescans the full ROS graph every ``rescan_period_sec``
  (default 2.0s) plus low-volume per-status processing. Raise ``rescan_period_sec``
  on large graphs.

Opt a bridge out entirely with its ``enable_*`` launch argument, e.g.
``ros2 launch ros2_medkit_gateway bringup.launch.py enable_log_bridge:=false``.

Multi-domain topology
---------------------

A robot that spans several ``ROS_DOMAIN_ID`` / ``RMW_IMPLEMENTATION`` values runs
**one bringup per domain**. The gateways are then federated into a single tree /
API / UI by peer aggregation (set ``aggregation.enabled`` plus ``peer_urls`` or
mDNS on the gateways). Each bringup must share its target stack's
``ROS_DOMAIN_ID``, ``RMW_IMPLEMENTATION`` and network to see it.
