^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_graph_watchdog
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-21)
------------------
* ``GET /x-medkit-watchdog`` reports ``tick``, the tick of the last successful gate update. It starts at 0 on each gateway start and only grows. ``schema_version`` is ``"1.1.0"`` (a new field only). A client can wait for N detector cycles and needs no fixed wait (`#956 <https://github.com/selfpatch/ros2_medkit/pull/956>`_)
* In hybrid discovery the ``param_drift`` detector's parameter client node ``_graph_watchdog_param_client`` is no longer listed as an unmanifested node in the linking report (`#832 <https://github.com/selfpatch/ros2_medkit/pull/832>`_)
* Test only: the e2e tests wait for detector ticks and have no fixed sleeps (`#956 <https://github.com/selfpatch/ros2_medkit/pull/956>`_), and the package registers a clang-tidy test (`#944 <https://github.com/selfpatch/ros2_medkit/pull/944>`_)
* Test only: the e2e tests start their nodes with the gateway, take the tracked-node baseline once every visible node is tracked, and wait for the ticks of the detector before they change a node (`#966 <https://github.com/selfpatch/ros2_medkit/pull/966>`_, `#989 <https://github.com/selfpatch/ros2_medkit/pull/989>`_, `#991 <https://github.com/selfpatch/ros2_medkit/pull/991>`_, `#996 <https://github.com/selfpatch/ros2_medkit/pull/996>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* Build only: the clang-format check lists the package's sources relative to the package (`#832 <https://github.com/selfpatch/ros2_medkit/pull/832>`_), and the package documentation builds without rosdoc2 warnings (`#893 <https://github.com/selfpatch/ros2_medkit/pull/893>`_)
* Contributors: @bburda, @ahmedsleem109, @foreverbeing, @mfaferek93

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* Presence ownership is kept only on a measured active state (`#732 <https://github.com/selfpatch/ros2_medkit/pull/732>`_)
* Follows the gateway's handling of its helper nodes: they run on the gateway node's context under hidden names (`#723 <https://github.com/selfpatch/ros2_medkit/pull/723>`_, `#725 <https://github.com/selfpatch/ros2_medkit/pull/725>`_)
* Not part of the rosdistro release: the package compiles gateway sources from the workspace, so it builds only inside the full source tree (`#796 <https://github.com/selfpatch/ros2_medkit/issues/796>`_)
* Contributors: @bburda

0.7.0 (2026-08-27)
------------------
* Initial release of the package: a gateway plugin that raises faults for silent failures in the ROS 2 graph - problems that leave every node alive and every topic present, so nothing in the stack reports them today. The package carries the plugin skeleton, a central reliability gate that holds raises until the graph has quiesced, and a detector registry. Detectors are configured under ``plugins.graph_watchdog.<key>``, each with a ``raise`` / ``advisory`` / ``off`` mode, and an unknown key under ``detectors.<id>`` is reported rather than silently ignored, so a typo cannot quietly disable a check (`#571 <https://github.com/selfpatch/ros2_medkit/pull/571>`_)
* ``qos_mismatch`` detector: raises ``GRAPH_QOS_MISMATCH`` for a publisher and subscriber whose QoS profiles cannot match, which leaves the connection silently unestablished (`#571 <https://github.com/selfpatch/ros2_medkit/pull/571>`_)
* ``orphan`` detector: raises ``GRAPH_ORPHAN`` for a one-sided topic - a publisher with no subscriber, or the reverse - but only when a complementary near-miss counterpart exists: same message type, a namespace and leaf within the configured edit distance, and the opposite side. A lone unsubscribed topic raises nothing. The pair is the signature of a remap or a topic-name typo, which is what the detector is for (`#578 <https://github.com/selfpatch/ros2_medkit/pull/578>`_)
* ``param_drift`` detector: raises ``GRAPH_PARAM_DRIFT`` when a node's live parameter value diverges from the declared expectation (`#580 <https://github.com/selfpatch/ros2_medkit/pull/580>`_)
* ``lifecycle_expectation`` detector: raises ``GRAPH_NODE_INACTIVE`` for a node named in ``require_active`` that is not in the ``active`` lifecycle state once its ``grace`` window has passed. It raises two further codes for the cases where the state could not be established at all: ``GRAPH_NODE_UNREADABLE`` when the lifecycle service does not answer, and ``GRAPH_NODE_NOT_MANAGED`` when the named node has no lifecycle to read. These are distinct codes on the wire, so a consumer filtering on ``GRAPH_NODE_INACTIVE`` alone sees neither unmeasured case. A node is matched by its ``App::id``, its full FQN, or the bare leaf of that FQN, and the grace streak is counted per node, so naming one node in two documented forms cannot halve the grace that was configured (`#587 <https://github.com/selfpatch/ros2_medkit/pull/587>`_)
* ``node_death`` detector: raises ``GRAPH_NODE_DISAPPEARED`` for a node that leaves the graph when nothing else is left to report it, with a suppression framework that decides ownership of a departure from knowledge rather than from silence. A node whose lifecycle state was never readable is admitted only provisionally, and is handed back the moment a label arrives saying the departure belonged to the lifecycle detector instead. Zero-config: there is no list of nodes to maintain (`#625 <https://github.com/selfpatch/ros2_medkit/pull/625>`_, `#624 <https://github.com/selfpatch/ros2_medkit/issues/624>`_)
* Two silent-fault classes are not delivered in this release. ``GRAPH_TF_STALE`` and ``GRAPH_LATENCY_BUDGET`` have their fault codes reserved in the frozen ``GRAPH_*`` namespace and land in later changes, each against its own issue
* The plugin keeps its ROS entities off the gateway executor, so an entity created and destroyed while the gateway runs cannot have its destructor run on an executor thread concurrently with a create on the same node
* Contributors: @bburda
