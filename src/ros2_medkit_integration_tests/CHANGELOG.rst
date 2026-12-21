^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_integration_tests
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-21)
------------------
* **Breaking:** ``create_test_launch()`` starts the demo nodes and the fault manager together with the gateway. The default of ``demo_delay`` is ``None``, it was ``2.0``. A test waits for what it needs: ``GatewayTestCase`` waits for health, and for discovery when the test sets ``MIN_EXPECTED_APPS``, ``REQUIRED_AREAS``, ``REQUIRED_APPS`` or ``REQUIRED_FUNCTIONS``. A test that checks a late start passes ``demo_delay`` (for example ``demo_delay=15.0``) (`#953 <https://github.com/selfpatch/ros2_medkit/pull/953>`_)
* ``wait_for_gateway(base_url, *, timeout=..., **request_kwargs)`` in ``ros2_medkit_test_utils.gateway_test_case`` waits until ``GET /health`` answers. A 401 or 403 counts as up, so a gateway with ``require_auth_for: all`` can be waited for. ``GatewayTestCase`` uses it (`#953 <https://github.com/selfpatch/ros2_medkit/pull/953>`_)
* ``create_gateway_node(refresh_log=True)`` makes the gateway log ``refresh pass <n> done``. ``entity_cache.wait_refresh_passes()`` blocks on those lines, and ``entity_cache.refresh_status()`` reads the pass counter from ``/health``. ``entity_cache.run_while_cache_unchanged()`` repeats a phase until the cache generation stayed the same (`#936 <https://github.com/selfpatch/ros2_medkit/pull/936>`_, `#888 <https://github.com/selfpatch/ros2_medkit/pull/888>`_)
* ``create_greenwave_node()`` is started with no topics. The new ``add_greenwave_topics(topics)`` calls greenwave's ``manage_topic`` service and returns once greenwave has found each topic, so no launch-order delay is needed (`#935 <https://github.com/selfpatch/ros2_medkit/pull/935>`_)
* New helper modules: ``entity_cache``, ``param_client.ParameterClient``, ``fault_manager_process.FaultManagerProcess`` and ``processes.node_pids``. ``ros_graph`` has new ``spinning_node``, ``wait_until``, ``wait_for_publishers``, ``probe_service`` and ``ros2_param``. ``ros2_param()`` waits for the node's parameter services, with a retry (`#890 <https://github.com/selfpatch/ros2_medkit/pull/890>`_, `#870 <https://github.com/selfpatch/ros2_medkit/pull/870>`_, `#641 <https://github.com/selfpatch/ros2_medkit/pull/641>`_, `#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_, `#819 <https://github.com/selfpatch/ros2_medkit/pull/819>`_, `#935 <https://github.com/selfpatch/ros2_medkit/pull/935>`_)
* ``full_feature_gateway_params()`` also loads the test update backend, and the new ``update_backend_params()`` returns the parameters for it. The updates routes exist only with an UpdateProvider plugin (`#917 <https://github.com/selfpatch/ros2_medkit/pull/917>`_, `#918 <https://github.com/selfpatch/ros2_medkit/pull/918>`_)
* New demo node ``demo_dynamic_param_node``. The ghost node injector can remove a node but keep its participant (`#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_, `#876 <https://github.com/selfpatch/ros2_medkit/pull/876>`_). New ``test_depend`` entries: ``test_msgs`` (#889), ``action_msgs`` (#891), ``python3-yaml`` (#864), ``greenwave_monitor_interfaces`` (#935), ``ros2cli`` and ``ros2param`` (#826) (`#826 <https://github.com/selfpatch/ros2_medkit/pull/826>`_, `#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_, `#889 <https://github.com/selfpatch/ros2_medkit/pull/889>`_, `#891 <https://github.com/selfpatch/ros2_medkit/pull/891>`_, `#935 <https://github.com/selfpatch/ros2_medkit/pull/935>`_)
* Test only: new suites for peer aggregation (forwarded entity names, executions, auth, cycles, silent and discovered peers) and for the secured profile (environment-based auth, protected mode, token semantics, TLS floor). More new suites cover rosbag retention, per-resource switches, the default OpenAPI contract, domain isolation of the introspection plugins and the trigger retry settings (`#827 <https://github.com/selfpatch/ros2_medkit/pull/827>`_, `#828 <https://github.com/selfpatch/ros2_medkit/pull/828>`_, `#829 <https://github.com/selfpatch/ros2_medkit/pull/829>`_, `#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_, `#831 <https://github.com/selfpatch/ros2_medkit/pull/831>`_, `#903 <https://github.com/selfpatch/ros2_medkit/pull/903>`_, `#808 <https://github.com/selfpatch/ros2_medkit/pull/808>`_, `#809 <https://github.com/selfpatch/ros2_medkit/pull/809>`_, `#810 <https://github.com/selfpatch/ros2_medkit/pull/810>`_, `#811 <https://github.com/selfpatch/ros2_medkit/pull/811>`_, `#812 <https://github.com/selfpatch/ros2_medkit/pull/812>`_, `#813 <https://github.com/selfpatch/ros2_medkit/pull/813>`_, `#814 <https://github.com/selfpatch/ros2_medkit/pull/814>`_, `#641 <https://github.com/selfpatch/ros2_medkit/pull/641>`_, `#834 <https://github.com/selfpatch/ros2_medkit/pull/834>`_, `#844 <https://github.com/selfpatch/ros2_medkit/pull/844>`_, `#857 <https://github.com/selfpatch/ros2_medkit/pull/857>`_, `#862 <https://github.com/selfpatch/ros2_medkit/pull/862>`_, `#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_, `#865 <https://github.com/selfpatch/ros2_medkit/pull/865>`_, `#917 <https://github.com/selfpatch/ros2_medkit/pull/917>`_, `#918 <https://github.com/selfpatch/ros2_medkit/pull/918>`_, `#947 <https://github.com/selfpatch/ros2_medkit/pull/947>`_, `#819 <https://github.com/selfpatch/ros2_medkit/pull/819>`_, `#938 <https://github.com/selfpatch/ros2_medkit/pull/938>`_)
* Test only: stability work in our own suites. Launch tests wait on events and have no start delays or fixed sleeps (`#935 <https://github.com/selfpatch/ros2_medkit/pull/935>`_, `#936 <https://github.com/selfpatch/ros2_medkit/pull/936>`_, `#953 <https://github.com/selfpatch/ros2_medkit/pull/953>`_, `#954 <https://github.com/selfpatch/ros2_medkit/pull/954>`_), the tests that bind UDP 5353 run one at a time (`#872 <https://github.com/selfpatch/ros2_medkit/pull/872>`_), and the Python tests run their children through ``ManagedProcess`` (`#934 <https://github.com/selfpatch/ros2_medkit/pull/934>`_)
* ``ros_graph.wait_until`` takes ``scale=False`` for a timeout that is already scaled, and ``wait_observed`` uses it (`#989 <https://github.com/selfpatch/ros2_medkit/pull/989>`_)
* Test only: new suites for fault records (ownership, recordings, freeze frames, locks and scope notifications), correlation clears, the fault stream across a restart, fault-trigger routes and request auditing (`#945 <https://github.com/selfpatch/ros2_medkit/pull/945>`_, `#946 <https://github.com/selfpatch/ros2_medkit/pull/946>`_, `#995 <https://github.com/selfpatch/ros2_medkit/pull/995>`_, `#1005 <https://github.com/selfpatch/ros2_medkit/pull/1005>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_), and more waits on events in existing suites (`#967 <https://github.com/selfpatch/ros2_medkit/pull/967>`_, `#968 <https://github.com/selfpatch/ros2_medkit/pull/968>`_, `#973 <https://github.com/selfpatch/ros2_medkit/pull/973>`_, `#989 <https://github.com/selfpatch/ros2_medkit/pull/989>`_, `#991 <https://github.com/selfpatch/ros2_medkit/pull/991>`_, `#996 <https://github.com/selfpatch/ros2_medkit/pull/996>`_)
* ``topics_test_plugin`` links on macOS, and the installed ``crash_backtrace.hpp`` compiles with Apple clang (`#803 <https://github.com/selfpatch/ros2_medkit/pull/803>`_, `#878 <https://github.com/selfpatch/ros2_medkit/pull/878>`_)
* Contributors: @bburda, @ahmedsleem109, @mfaferek93, @foreverbeing, @g0l0va, @idesign0

0.7.2 (2026-11-19)
------------------
* The package builds as a binary package again. ``topics_test_plugin`` and its lookup of ``ros2_medkit_gateway`` are inside ``BUILD_TESTING``, because the gateway is a ``test_depend``. 0.7.1 failed to build on the buildfarm for Jazzy and Lyrical (`#805 <https://github.com/selfpatch/ros2_medkit/issues/805>`_). The binary package no longer installs ``topics_test_plugin`` (`#806 <https://github.com/selfpatch/ros2_medkit/pull/806>`_)
* Contributors: @mfaferek93

0.7.1 (2026-11-18)
------------------
* Test only: coverage for recording manifests and per-file downloads, the gateway's helper nodes, fault lists on a chain of gateways, trigger and subscription paths, and steadier timing in the launch tests
* Contributors: @bburda, @mfaferek93

0.7.0 (2026-08-27)
------------------
* Every integration launch test runs on its own DDS domain, taken when the test starts and held through an open socket for exactly as long as it runs, so a crash or a SIGKILL releases it the same way an ordinary exit does. This replaces the hand-maintained per-package domain pools, which had to stay pairwise disjoint because colcon runs one ctest per package in parallel and a CTest ``RESOURCE_LOCK`` binds only inside a single ctest run (`#551 <https://github.com/selfpatch/ros2_medkit/pull/551>`_, `#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_)
* Feature tests are registered by glob: a file dropped into ``test/features/*.test.py`` is registered with its port and domain assigned automatically, so no explicit registration is needed and none can bypass ``GATEWAY_TEST_PORT``
* Inline gateways and fault managers go through the shared launch helpers rather than each test hand-building its own, which also fixed the SIGKILL these tests hit under coverage instrumentation (`#554 <https://github.com/selfpatch/ros2_medkit/pull/554>`_)
* The Python in this package is linted (`#598 <https://github.com/selfpatch/ros2_medkit/pull/598>`_), and the package is instrumented for coverage (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_)
* Flaky suites are fixed at their cause rather than retried: the OPC UA Alarms and Conditions test, the action-status and diagnostic-bridge fault paths, the operation-handlers fixture, ``type_info`` caching and the documentation linkcheck (`#504 <https://github.com/selfpatch/ros2_medkit/pull/504>`_, `#636 <https://github.com/selfpatch/ros2_medkit/pull/636>`_)
* Contributors: @bburda, @mfaferek93, @YueBit

0.6.0 (2026-06-22)
------------------
* New suites covering the SOVD entity status endpoints (REQ_INTEROP_076), lifecycle-aware app and component status (`#455 <https://github.com/selfpatch/ros2_medkit/pull/455>`_), and fault-storm capture liveness under bounded concurrency (`#456 <https://github.com/selfpatch/ros2_medkit/pull/456>`_)
* Contributors: @bburda

0.5.0 (2026-06-08)
------------------
* New peer-aggregation suites: peer aggregation, cross-ECU fan-out across all resource types, daisy-chain hierarchical aggregation, leaf-collision aggregation, and cross-ECU log aggregation
* New SOVD-aligned entity-model suites: runtime entity model, flat entity tree without areas, hybrid suppression, and per-entity fault scope isolation
* New OpenAPI conformance suites: ``test_openapi_callability`` and ``test_openapi_response_drift`` validate the published spec against live responses
* New graph-event discovery suite covering rclcpp graph-event driven discovery refresh
* Coverage for the ``GET /apps/{id}/belongs-to`` discovery endpoint, nested ``x-medkit`` vendor payloads (`#385 <https://github.com/selfpatch/ros2_medkit/issues/385>`_), version-info aggregation, and pending-after-register update status (`#378 <https://github.com/selfpatch/ros2_medkit/issues/378>`_)
* Tests: centralized ``ROS_DOMAIN_ID`` allocation and widened shutdown timeouts for sanitizer overhead
* Contributors: @bburda, @eclipse0922

0.4.0 (2026-03-20)
------------------
* Integration tests for SOVD resource locking (acquire, release, extend, fault clear with locks, expiration, parent propagation)
* Integration tests for SOVD script execution endpoints (all formats, params, output, failure, lifecycle)
* Integration tests for graph provider plugin (external plugin loading, entity introspection)
* Integration tests for beacon discovery plugins (topic beacon, parameter beacon)
* Integration tests for OpenAPI/docs endpoint
* Integration tests for logging endpoints (``/logs``, ``/logs/configuration``)
* Integration tests for linux introspection plugins (launch_testing and Docker-based)
* Port isolation per integration test via CMake-assigned unique ports
* ``ROS_DOMAIN_ID`` isolation for integration tests
* Build: use shared cmake modules from ``ros2_medkit_cmake`` package
* Contributors: @bburda

0.3.0 (2026-02-27)
------------------
* Refactored integration test suite into dedicated ``ros2_medkit_integration_tests`` package (`#227 <https://github.com/selfpatch/ros2_medkit/pull/227>`_)
* Multi-distro CI support for ROS 2 Humble, Jazzy, and Rolling (`#219 <https://github.com/selfpatch/ros2_medkit/pull/219>`_, `#242 <https://github.com/selfpatch/ros2_medkit/pull/242>`_)
* Contributors: @bburda
