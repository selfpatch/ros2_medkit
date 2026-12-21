^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_cmake
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-21)
------------------
* Test runner: a test is stopped at its own deadline. ``ROS2MedkitTestDomain.cmake`` sets ``MEDKIT_TEST_DEADLINE`` from the test's ``TIMEOUT`` and raises the CTest ``TIMEOUT`` by 30 s. At the deadline the runner prints every process of the test with its stack (``py-spy`` for Python, else ``eu-stack`` or ``gdb``) and kills the whole tree. A process the test leaves running 5 s after its command exits is reported by pid and command line, then killed. The domain gate fails a wrapped test that has no deadline (`#923 <https://github.com/selfpatch/ros2_medkit/pull/923>`_)
* New Python module ``medkit_test_harness``, installed on the Python path. ``ManagedProcess`` starts a child in its own session, reads its output on a thread so a full pipe never blocks it, waits for lines with a deadline, and stops the whole process group (SIGTERM, then SIGKILL) on exit. ``ament_cmake_python`` is a new ``buildtool_depend`` (`#934 <https://github.com/selfpatch/ros2_medkit/pull/934>`_)
* Both test runners set ``PYTHONUNBUFFERED=1`` unless the caller set it, so the log of a Python test killed at its timeout keeps its last lines. A test registered with plain ``ament_add_pytest_test`` does not go through the runner (`#922 <https://github.com/selfpatch/ros2_medkit/pull/922>`_)
* The shared-memory sweep after each test removes only the data segments of dead participants, and a Fast DDS port file whose header is still not written after 10 s. It no longer runs ``fastdds shm clean``, which could remove a port a live participant was creating (`#874 <https://github.com/selfpatch/ros2_medkit/pull/874>`_, `#902 <https://github.com/selfpatch/ros2_medkit/pull/902>`_)
* The sweep takes a shared lock on ``/dev/shm/medkit_shm_sweep.lock``. A test that kills a participant and checks its own wrapper's sweep sets ``MEDKIT_TEST_SHM_EXCLUSIVE=1`` to hold the lock exclusively (`#819 <https://github.com/selfpatch/ros2_medkit/pull/819>`_)
* New ``MEDKIT_TEST_MDNS_EXCLUSIVE=1`` test environment variable. The wrapper holds an exclusive lock on ``/dev/shm/medkit_mdns_5353.lock`` while the test runs, so tests that bind UDP 5353 run one at a time, also across packages (`#872 <https://github.com/selfpatch/ros2_medkit/pull/872>`_)
* Tests keep DDS discovery on the host: ``ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST``, or ``ROS_LOCALHOST_ONLY=1`` on Humble. The wrapper removes an inherited ``ROS_STATIC_PEERS``. On Humble it sets ``MaxAutoParticipantIndex`` to 120 in ``CYCLONEDDS_URI``, so a test can start more than ten processes (`#832 <https://github.com/selfpatch/ros2_medkit/pull/832>`_)
* clang-tidy runs on a deduplicated copy of ``compile_commands.json``: a new CTest fixture ``clang_tidy_prepare`` keeps the first command for each source file. The original database stays unchanged (`#944 <https://github.com/selfpatch/ros2_medkit/pull/944>`_)
* New function ``medkit_link_std_filesystem(<target>)`` links ``stdc++fs`` for GCC older than 9.1 (Humble on RHEL 8). ``medkit_find_cpp_httplib()`` falls back to the vendored copy when the installed cmake config is older than 0.14 (`#893 <https://github.com/selfpatch/ros2_medkit/pull/893>`_)
* ``medkit_target_dependencies()`` links MODULE plugins with ``-undefined dynamic_lookup`` on macOS (`#878 <https://github.com/selfpatch/ros2_medkit/pull/878>`_)
* New header ``medkit_test/wait_until.hpp`` for C++ tests. ``medkit_test::wait_until(condition, timeout, interval = 10ms)`` calls the condition until it returns true or the timeout passes, and multiplies the timeout by ``MEDKIT_TEST_TIME_SCALE``. Every ``medkit_add_gtest`` and ``medkit_add_gmock`` target has it on its include path, and ``MEDKIT_TEST_INCLUDE_DIR`` names its directory for other targets (`#937 <https://github.com/selfpatch/ros2_medkit/pull/937>`_)
* ``medkit_find_yaml_cpp()`` moves to the new module ``ROS2MedkitYamlCpp.cmake``, which ``ros2_medkit_serialization`` also installs. It keeps the namespaced target ``yaml-cpp::yaml-cpp``, wraps the older ``yaml-cpp`` target and falls back to the system library (`#994 <https://github.com/selfpatch/ros2_medkit/pull/994>`_)
* ``medkit_test_harness`` has ``pidfd_open(pid)``, which makes the ``pidfd_open`` system call when the Python build has no ``os.pidfd_open``. The tests of the harness and of the test watchdog use it, so they also run with such a Python (`#978 <https://github.com/selfpatch/ros2_medkit/pull/978>`_)
* Contributors: @bburda, @ahmedsleem109, @foreverbeing, @idesign0

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* Test support: shared memory of killed Fast DDS participants is reclaimed after each test, ``fastdds`` is run through ``sh`` when its launcher has no shebang, and a failed clean is reported (`#708 <https://github.com/selfpatch/ros2_medkit/pull/708>`_)
* Contributors: @bburda

0.7.0 (2026-08-27)
------------------
* ``ROS_DOMAIN_ID`` isolation is allocated at run time instead of from a hand-maintained table. A test registered through ``medkit_add_gtest``, ``medkit_add_gmock``, ``medkit_add_launch_test``, ``medkit_add_pytest_test`` or ``medkit_add_wrapped_test`` takes a domain when it starts and holds it through an open socket for exactly as long as it runs, so a crash or a SIGKILL releases it the same way an ordinary exit does. The isolation reaches across packages, which a CTest ``RESOURCE_LOCK`` cannot, because colcon runs one ctest per package in parallel. ``medkit_test_needs_no_domain()`` opts out a test that creates no ROS node. The usable band excludes the domains whose RTPS port slice falls inside the kernel ephemeral port range (`#551 <https://github.com/selfpatch/ros2_medkit/pull/551>`_, `#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_)
* Launch tests are no longer registered in a system package build, where they failed as a group and were reported as passing anyway because bloom runs the test step permissively; the macro now owns their properties instead of each package setting them (`#608 <https://github.com/selfpatch/ros2_medkit/pull/608>`_, `#602 <https://github.com/selfpatch/ros2_medkit/issues/602>`_)
* clang-tidy analyses a package's translation units in parallel, with the job count capped for an 8 GB machine and packages serialised so the cap holds, cutting PR feedback time from about 56 minutes to about 35 (`#588 <https://github.com/selfpatch/ros2_medkit/pull/588>`_, `#590 <https://github.com/selfpatch/ros2_medkit/pull/590>`_)
* Every C++ package is instrumented for coverage, and every package that lints exports a compile database (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_)
* Sanitizer builds keep their asserts, and the build reports what ccache did (`#590 <https://github.com/selfpatch/ros2_medkit/pull/590>`_)
* Contributors: @bburda

0.6.0 (2026-06-22)
------------------
* ``ROS2MedkitTestDomain``: carve dedicated ``ROS_DOMAIN_ID`` ranges for the new log bridge (210-214) and action-status bridge (215-219) test suites out of the integration-tests range (`#422 <https://github.com/selfpatch/ros2_medkit/pull/422>`_)
* Contributors: @mfaferek93

0.5.0 (2026-06-08)
------------------
* ``ROS2MedkitWarnings.cmake`` module centralizes compiler warning flags across all packages, with selective ``-Werror`` (namespaced ``MEDKIT_ENABLE_WERROR``, defaults OFF) applied only to flags safe against external headers
* ``ROS2MedkitSanitizers.cmake`` module adds ASan/UBSan and TSan support for sanitizer CI jobs
* ``ROS2MedkitTestDomain.cmake`` centralizes ``ROS_DOMAIN_ID`` allocation for per-test DDS isolation
* Vendored cpp-httplib 0.14.3 as a build-farm fallback (``VENDORED_DIR`` parameter), marked as a SYSTEM include to suppress third-party warnings
* ``medkit_find_cpp_httplib`` caps cpp-httplib at ``< 0.20`` across both the pkg-config and ``find_package(httplib)`` tiers, so distros shipping 0.20+ (Ubuntu 26.04 ships 0.26, which dropped the multipart ``Request::has_file`` API the gateway uses) fall through to the vendored 0.14.3 header instead of failing the build; ``ROS2MedkitCompat.cmake`` extended to cover ROS 2 Lyrical / Ubuntu 26.04 Resolute (rclcpp 32, ``yaml_cpp_vendor`` target export, ``ament_target_dependencies`` removal in ament_cmake 2.8.5+), which replaces Rolling in CI (`#405 <https://github.com/selfpatch/ros2_medkit/pull/405>`_)
* Contributors: @bburda, @mfaferek93

0.4.0 (2026-03-20)
------------------
* Initial release - shared cmake modules extracted from gateway package (`#294 <https://github.com/selfpatch/ros2_medkit/pull/294>`_)
* ``ROS2MedkitCcache.cmake`` - auto-detect ccache for faster incremental rebuilds
* ``ROS2MedkitLinting.cmake`` - centralized clang-tidy configuration (opt-in locally, mandatory in CI)
* ``ROS2MedkitCompat.cmake`` - multi-distro compatibility shims for ROS 2 Humble/Jazzy/Rolling
* Contributors: @bburda
