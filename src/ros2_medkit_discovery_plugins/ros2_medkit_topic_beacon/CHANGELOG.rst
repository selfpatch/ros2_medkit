^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_topic_beacon
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-15)
------------------
* The age of a hint is computed against the gateway node's clock. Before, it used the system clock. With ``use_sim_time`` on the gateway, a publisher that stamps its hints in simulation time no longer has every hint expire on arrival. If only the publisher is on simulation time, its hints still expire on arrival (`#869 <https://github.com/selfpatch/ros2_medkit/pull/869>`_)
* Build only: the clang-format check lists the package's sources relative to the package (`#832 <https://github.com/selfpatch/ros2_medkit/pull/832>`_), and the package documentation builds without rosdoc2 warnings (`#893 <https://github.com/selfpatch/ros2_medkit/pull/893>`_)
* Contributors: @bburda, @jayden1711, @mfaferek93

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* Configuration values are bounded: ``max_messages_per_second`` at 10000 (0.7.0 took any larger value, ``+inf`` too), ``beacon_ttl_sec`` and ``beacon_expiry_sec`` at 2147483647 s, and ``max_hints`` at 1..2147483647 (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* Contributors: @bburda

0.7.0 (2026-08-27)
------------------
* Build and test only: every integration launch test runs on its own DDS domain, taken when the test starts and released when it ends, so a crash frees the domain the same way an ordinary exit does (`#551 <https://github.com/selfpatch/ros2_medkit/pull/551>`_, `#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_). The usable band excludes the domains whose RTPS port slice falls inside the kernel ephemeral port range, where any process on the machine can steal a port and kill a node with a bind failure
* Build: the package is instrumented for coverage (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_)
* Contributors: @bburda

0.6.0 (2026-06-22)
------------------
* No functional changes; version bump for the coordinated 0.6.0 release.
* Contributors: @bburda

0.5.0 (2026-06-08)
------------------
* Migrated ``TopicBeaconPlugin`` to the ``get_routes()`` plugin API
* Added shutdown guards and ``noexcept`` destructors (with ``override``) that reset rclcpp resources before member destruction, preventing teardown SIGSEGV
* Added post-shutdown guard unit tests
* Build: adopt the centralized ``ROS2MedkitWarnings`` cmake module
* Contributors: @bburda

0.4.0 (2026-03-20)
------------------
* Initial release - topic-based beacon discovery plugin
* ``TopicBeaconPlugin`` with push-based topic subscription for entity enrichment
* ``x-medkit-topic-beacon`` vendor extension REST endpoint
* Stamp-based TTL for topic beacon hints
* Diagnostic logging for beacon hint processing
* Contributors: @bburda
