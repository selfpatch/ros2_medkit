^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_opcua
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-22)
------------------
* **Breaking:** a ``plugins.opcua.auto_browse`` object without ``enabled`` turns the address-space walk on only when it sets ``root_nodes``, ``max_depth``, ``max_nodes``, ``namespace_allow`` or ``namespace_deny``. In 0.7.x any such object turned it on, so ``auto_browse: {infer_writable: false}`` beside a curated node map started a walk. To keep the walk, set ``enabled: true`` (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* A node map entry can name its node by ``browse_path`` or by ``node_id``, with a new top-level ``namespaces:`` map of aliases to namespace URIs. A step is ``<alias>:<BrowseName>``, ``<index>:<BrowseName>`` or ``*`` for any child, so a map written against a companion specification fits every server that implements it. Paths are resolved after each connect, so a server that renumbers its namespaces is followed to the new NodeIds. An entry whose path the live session does not have is not read, and a write to it answers 503 (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* State registers: ``fault_enum.ok_values`` lists healthy values beside ``ok_value``. ``inhibit_when`` and ``only_when`` gate any detection entry on another polled point of the map: ``inhibit_when`` raises no fault while the gate point reads one of ``values``, and ``only_when`` evaluates the rule only while it does. The load fails when the gate names a missing point or the entry itself, or when its ``values`` is empty or is not a list of integers (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* ``x-plc-status`` has ``last_error``, the OPC UA status name of the last failure of the link (for example ``BadCertificateUntrusted``, ``BadSecurityChecksFailed``, ``BadUserAccessDenied``, or ``BadConfigurationError`` for an unusable key, certificate or security policy). It has ``unresolved_browse_paths``, the ``browse_path`` entries with no NodeId on the live session. The route no longer waits for a connect in progress (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* A session the server refused no longer counts as connected: ``x-plc-status`` reports ``connected: false``. Before, it reported ``true`` while every read failed (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* Fixed a gateway crash (SIGSEGV) when the link to a secured server dropped. The client configuration of a secured connection now lives as long as the client (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* Native alarms: the ConditionId clause of the event filter carries an empty BrowsePath, so a Siemens S7-1500 no longer answers with a null ConditionId that dropped every alarm. ConditionRefresh is reconciled per alarm source, so a reconnect no longer clears the live alarms of the other source. An array in an event field no longer drops the notification. ``match_message`` is accepted as a key in ``event_alarms`` (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* An array value is a bad read and no longer terminates the gateway: ``auto_browse`` skips the node, and polling or a subscription drops it (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* The report and the clear of one fault code reach the fault manager in order, one call at a time per code. A call unanswered for 5 s no longer holds its code. Before, an alarm that came and went inside one publishing interval could stay raised (`#783 <https://github.com/selfpatch/ros2_medkit/pull/783>`_)
* In subscription mode the plugin reads every subscribed point once before it creates the data subscription, at start and after every reconnect. ``GET /data`` serves values at once. Before, it served null or stale values until the first publish (`#680 <https://github.com/selfpatch/ros2_medkit/pull/680>`_)
* ``GET /apps/{id}/data`` for an OPC UA app has an ``x-medkit`` block with ``connected`` and ``timestamp``. A ``PLC_COMMS_LOST`` freeze frame carries both. With the gateway's changes the fault of the PLC component gets one frame per hosted app, and a plugin entity's frame can survive a gateway restart, see the gateway changelog (`#681 <https://github.com/selfpatch/ros2_medkit/pull/681>`_, `#680 <https://github.com/selfpatch/ros2_medkit/pull/680>`_)
* Built for plugin API version 9. Capabilities and fault lists are addressed by entity type, so a local entity that shares an id with a plugin entity is not mixed up with it (`#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* A ``PLC_COMMS_LOST`` decision is also logged when the fault manager holds no ``PLC_COMMS_LOST`` record for this bridge (log line ``No PLC_COMMS_LOST stands - nothing to clear.``) (`#956 <https://github.com/selfpatch/ros2_medkit/pull/956>`_)
* OpenPLC tank demo: ``start.sh`` starts a ``fault_manager_node`` before the gateway, so ``GET /api/v1/faults`` answers and a PLC alarm becomes a fault. It waits for ``/fault_manager/report_fault`` once and does not list the services again (`#790 <https://github.com/selfpatch/ros2_medkit/pull/790>`_, `#906 <https://github.com/selfpatch/ros2_medkit/pull/906>`_). The named volume ``ros2-medkit-opcua-state`` keeps ``faults.db`` and the entity freeze frames across ``stop.sh`` and ``start.sh`` (`#680 <https://github.com/selfpatch/ros2_medkit/pull/680>`_)
* Builds on macOS: the vendored open62541 archives are hidden and ``DateTime`` is converted to ``system_clock`` precision (`#878 <https://github.com/selfpatch/ros2_medkit/pull/878>`_). A Release build no longer prints ``-Wnull-dereference`` warnings from reading a certificate file (`#816 <https://github.com/selfpatch/ros2_medkit/pull/816>`_)
* Test only: the OPC UA integration tests run their processes through ``ManagedProcess`` (`#934 <https://github.com/selfpatch/ros2_medkit/pull/934>`_) and wait for the comms-lost decision and have no fixed sleeps (`#956 <https://github.com/selfpatch/ros2_medkit/pull/956>`_)
* ``reconnect_interval_ms`` (new, default 5000, range 100-60000) sets the first wait after a failed connect. Each further failure still doubles the wait, up to 60 s or up to the discovery ``interval_s`` while discovery scans again, and never below this value. A value out of range or not an integer is refused with a warning, and the default is kept (`#991 <https://github.com/selfpatch/ros2_medkit/pull/991>`_)
* The plugin sends a ``source_id`` with each ``ClearFault``, so for a ``per_source`` code it clears the right record. A clear of a device alarm sends the entity id of the plugin. The ``PLC_COMMS_LOST`` probe and clear send the component id the fault was raised under. A clear through REST (``clear_fault_record``) sends the owner of the record that the gateway resolved (`#1004 <https://github.com/selfpatch/ros2_medkit/pull/1004>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* Contributors: @bburda, @mfaferek93, @ahmedsleem109, @idesign0

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* **Breaking:** read-only is a property of the build, not a setting. The default build and the published images carry no controller write path: a write the build does not carry is refused with ``501``, ``POST /apps/{id}/x-plc-operations/{op}`` is not registered and answers ``404``, and ``acknowledge_fault`` and ``confirm_fault`` are refused. ``x-plc-status`` has a new field ``write_capable``. A warning is logged only for a write setting someone wrote. A write-capable plugin is built with ``-DMEDKIT_OPCUA_READ_ONLY=OFF`` (`#657 <https://github.com/selfpatch/ros2_medkit/pull/657>`_)
* Node-map points take ``raise_after_samples`` and ``raise_after_ms``, so a fault is raised only after the condition has held (`#767 <https://github.com/selfpatch/ros2_medkit/pull/767>`_)
* The plugin rescans while it is disconnected and heals ``PLC_COMMS_LOST`` on connect. ``discovery.interval_s`` sets the rescan period: unset means 30 s, and ``0`` turns the rescan off. The 0.7.0 README example set ``interval_s: 0``, so a configuration copied from it never rescans (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* The plugin binds to the ApplicationUri of the first server it reaches and drops a session with any other server, also at the same address. Without ``endpoint_url`` the binding is stored in ``discovery.binding_file`` (default ``/var/lib/ros2_medkit/opcua/binding``, environment ``OPCUA_DISCOVERY_BINDING_FILE``). To replace a PLC, delete that file and restart the gateway. With ``endpoint_url`` a restart is enough (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* In config-less mode the component gets a new id from the device nameplate once a session comes up (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* The plugin's clears keep correlated symptoms: ``DELETE /{entity}/faults/{code}`` on an OPC UA entity and the ``PLC_COMMS_LOST`` clear set ``skip_correlation_auto_clear``. 0.7.0 cleared the symptoms too (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* New key ``fault_service_timeout_ms``, default 5000 (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* The session is ended on a closed connection even when the channel still reads open, and it is closed before its event contexts are released (`#774 <https://github.com/selfpatch/ros2_medkit/pull/774>`_). Subscription mode is serviced without event alarms configured (`#766 <https://github.com/selfpatch/ros2_medkit/pull/766>`_)
* The report and the clear of one fault are handed over in the order they were worked out, and the fault-service clients are created, used and destroyed on the plugin's own threads
* Contributors: @bburda, @mfaferek93, @ahmedsleem109

0.7.0 (2026-08-27)
------------------
* Config-less discovery. A read-only network scan finds the OPC UA server instead of requiring its endpoint up front (`#509 <https://github.com/selfpatch/ros2_medkit/pull/509>`_), ``auto_browse`` walks the address space recursively and builds the SOVD tree from it (`#510 <https://github.com/selfpatch/ros2_medkit/pull/510>`_), and identity, writability and fault triggers are read from the device itself rather than declared in a node map (`#544 <https://github.com/selfpatch/ros2_medkit/pull/544>`_)
* Native OPC UA Alarms and Conditions become medkit faults with no configuration (`#511 <https://github.com/selfpatch/ros2_medkit/pull/511>`_). Alarms are routed to distinct faults by message substring (`#506 <https://github.com/selfpatch/ros2_medkit/pull/506>`_), ``severity`` is accepted as an alias in ``event_alarms`` (`#501 <https://github.com/selfpatch/ros2_medkit/pull/501>`_), and events that are not conditions are dropped from the alarm path instead of being reported as alarms (`#552 <https://github.com/selfpatch/ros2_medkit/pull/552>`_)
* Asset identity is populated from the device nameplate, including ``order_code`` (`#492 <https://github.com/selfpatch/ros2_medkit/pull/492>`_, `#499 <https://github.com/selfpatch/ros2_medkit/pull/499>`_)
* ``PLC_COMMS_LOST`` is raised when the connection to the PLC drops, so a lost link is a reported fault rather than an absence of data (`#507 <https://github.com/selfpatch/ros2_medkit/pull/507>`_)
* Security and reconnect hardening: a secure connection profile, replay of alarm state after a reconnect, and correct handling of several simultaneous alarms (`#485 <https://github.com/selfpatch/ros2_medkit/pull/485>`_)
* Fixed a data race between the REST thread and the poll thread on the pending-report buffer that crashed the gateway with a SIGSEGV (`#519 <https://github.com/selfpatch/ros2_medkit/pull/519>`_, `#521 <https://github.com/selfpatch/ros2_medkit/issues/521>`_)
* Fault detection moved onto the shared ``ros2_medkit_fault_detection`` evaluator, and the node map enforces global fault-code uniqueness so two rules cannot claim the same code (`#486 <https://github.com/selfpatch/ros2_medkit/pull/486>`_)
* This package is still excluded from the rosdistro binary release pending vendoring of open62541pp (`#366 <https://github.com/selfpatch/ros2_medkit/issues/366>`_)
* Contributors: @bburda, @mfaferek93

0.6.0 (2026-06-22)
------------------
* No functional changes; version bump for the coordinated 0.6.0 release.
* Contributors: @bburda

0.5.0 (2026-06-08)
------------------
* Native OPC-UA Part 9 ``AlarmConditionType`` event subscription. The plugin now subscribes to vendor-defined alarms (Siemens S7-1500 ``Program_Alarm`` / ProDiag, Beckhoff TF6100, CodeSys 3.5+, Rockwell via FactoryTalk Linx) and bridges each event into the SOVD fault lifecycle. Configured via a new top-level ``event_alarms:`` block in the node map YAML; mutually exclusive per entry with the existing threshold-based ``alarm`` form. (issue #386)
* New SOVD operations on entities that host alarm sources: ``acknowledge_fault`` invokes the inherited ``Acknowledge`` method on the live ``ConditionId`` (i=9111, EventId tracked per Part 9 §5.7.3); ``confirm_fault`` invokes ``Confirm`` (i=9113). Both accept an optional ``comment`` rendered as ``LocalizedText`` on the server.
* ``OpcuaClient`` gains ``add_event_monitored_item`` / ``remove_event_monitored_item`` / ``call_method`` and a generation counter that filters callbacks fired from defunct subscriptions after a reconnect. Heap-owned ``EventCallbackContext`` resolves the open62541pp / raw-C lifetime hazard.
* Header-only ``AlarmStateMachine`` mapping ``EnabledState x ShelvingState x ActiveState x AckedState x ConfirmedState x BranchId`` to SOVD ``CONFIRMED / HEALED / CLEARED / Suppressed``. Full transition table documented in ``design/index.rst``.
* ``ConditionRefresh`` (Server method i=3875) is invoked on subscribe and on every reconnect, with ``RefreshStartEvent`` / ``RefreshEndEvent`` bracketing tracked for diagnostics.
* New ``test_alarm_server`` fixture (open62541-based, full namespace 0 + alarms enabled) emits AlarmConditionType events on stdin commands; integration test ``run_alarm_tests.sh`` runs in CI alongside the existing OpenPLC threshold suite. The fixture builds by default via the workspace ``colcon build`` (gated on ``MEDKIT_OPCUA_BUILD_ALARM_SERVER`` which defaults to ON; ``ExternalProject_Add`` rebuilds open62541 with ``UA_NAMESPACE_ZERO=FULL`` and alarms ON, with a serial sub-build to dodge the upstream ``-j`` race on ``namespace0_generated.c``).
* New CTest wrapper ``test_alarm_server_smoke`` boots the fixture on an ephemeral port and runs the asyncua smoke test against it; skips with CTest exit 77 (treated as pass) when ``asyncua`` is not importable, so iterating on plugin code without the Python dependency does not fail the suite.
* Contributors: @mfaferek93, @bburda

0.4.0 (2026-04-11)
------------------
* Initial release
* ``OpcuaPlugin`` implementation of ``GatewayPlugin`` and ``IntrospectionProvider`` that bridges OPC-UA capable PLCs into the SOVD entity tree
* REST endpoints via the new ``get_routes()`` plugin API: ``x-plc-data``, ``x-plc-operations``, ``x-plc-status``
* Vendor capabilities registered per entity - only PLC-backed apps and the PLC runtime component advertise the ``x-plc-*`` endpoints
* Full OPC 10000-6 section 5.3.1.10 node identifier support (``i=`` numeric, ``s=`` string, ``g=`` GUID, ``b=`` opaque ByteString); example node maps for OpenPLC, Siemens S7-1500 TIA Portal, Beckhoff TwinCAT 3, Allen-Bradley via Kepware and KUKA KR C5
* ``NodeMap`` driven by YAML configuration - same binary serves any OPC-UA compliant server by changing the node map file
* Deterministic entity ordering in ``IntrospectionResult`` output (entries sorted by id)
* Threshold-based PLC alarm detection routed to SOVD faults via ``ros2_medkit_msgs`` services ``ReportFault`` / ``ClearFault``
* Optional bridging of numeric PLC values to ROS 2 ``std_msgs/Float32`` topics from ``set_context()``
* Type-aware writes with per-node range validation
* Robust connection-loss detection: all three OPC-UA client paths (``read_value``, ``read_values``, ``write_value``) mark the connection as dropped on terminal status codes so ``OpcuaPoller`` reconnect kicks in without stalling
* Polling mode (default) and OPC-UA subscription mode, backed by ``open62541pp`` v0.16.0
* Integration test suite against an OpenPLC IEC 61131-3 tank demo container
* Contributors: @mfaferek93
