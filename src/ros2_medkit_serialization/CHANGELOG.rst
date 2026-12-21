^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_serialization
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-21)
------------------
* A fixed array of messages given too many elements throws and no longer writes past the array. Before, a write with three elements into ``Inner[2]`` ended the gateway with a segmentation fault. A failed ``from_json`` no longer leaks the message and a failed ``serialize`` no longer frees it twice. ``from_json`` and ``from_json_to_message`` throw ``JsonConversionError`` when dynmsg throws (`#889 <https://github.com/selfpatch/ros2_medkit/pull/889>`_)
* **Breaking:** a value is read as the type of its field. A ``string`` holding ``"123"``, ``"true"`` or ``"null"`` stays a JSON string, an empty array is ``[]`` (it was ``null``, also in ``default_value``), a ``uint64`` is an exact integer and a whole ``float64`` reads ``1.0``. In the schema ``byte`` and ``char`` are integers (0 to 255), ``wchar`` is an integer (0 to 65535), integer types carry ``minimum`` and ``maximum``, ``string<=N`` carries ``maxLength`` and ``T[<=N]`` carries ``maxItems``. NaN and infinity stay the strings ``".nan"``, ``".inf"`` and ``"-.inf"``. A ``uint64`` above the int64 range is written back correctly. **Upgrade:** compare read values by the field type: a whole ``float64`` reads ``1.0``, a ``string`` of digits stays a string, an empty array is ``[]`` (`#890 <https://github.com/selfpatch/ros2_medkit/pull/890>`_)
* **Breaking:** ``JsonSerializer::validate`` checks a write against its type before it is converted, and ``from_json``, ``from_json_to_message`` and ``serialize`` call it. Data that does not fit throws ``InvalidMessageError`` naming up to 20 fields: an unknown key, a wrong JSON type, an integer out of range, a string or array over its limit, a fixed array of the wrong length, ``null``. The gateway answers 400 ``invalid-parameter`` with ``parameters.fields``. Before, such a write was truncated, dropped a misspelt key or answered 500. A client that relied on that has to send data that fits. ``parameters: []`` of an execution is refused. A write to a sequence with a default replaces the default. Before, the written items were appended to it (`#891 <https://github.com/selfpatch/ros2_medkit/pull/891>`_)
* The installed CMake config resolves yaml-cpp itself. A package that finds ``ros2_medkit_serialization`` gets a working yaml-cpp target also when the system yaml-cpp names its target ``yaml-cpp`` (Humble on Ubuntu 22.04). Before, the exported interface named ``yaml-cpp::yaml-cpp``, and the configure step of that package failed (`#994 <https://github.com/selfpatch/ros2_medkit/pull/994>`_)
* Contributors: @ahmedsleem109, @bburda, @foreverbeing

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* No changes. Version aligned with the rest of the stack

0.7.0 (2026-08-27)
------------------
* Build and test only: the package is instrumented for coverage (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_), its ROS-dependent tests take a DDS domain at run time from the shared allocator while the pure-logic ones are opted out (`#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_), and clang-tidy no longer reports findings in vendored headers that the header filter matched
* Contributors: @bburda, @mfaferek93

0.6.0 (2026-06-22)
------------------
* ``TypeIntrospection`` resolves service and action ``type_info`` schemas lazily and caches them as shared, immutable per-type objects, so discovery no longer rebuilds and deep-copies operation schemas on every refresh (`#462 <https://github.com/selfpatch/ros2_medkit/pull/462>`_)
* Contributors: @bburda

0.5.0 (2026-06-08)
------------------
* ``TypeIntrospection`` relocated into this package as part of the gateway core / ROS 2 layer split
* Build: adopt the centralized ``ROS2MedkitWarnings`` and ``ROS2MedkitSanitizers`` cmake modules
* Contributors: @bburda

0.4.0 (2026-03-20)
------------------
* Enable ``POSITION_INDEPENDENT_CODE`` for MODULE target compatibility
* Build: use shared cmake modules from ``ros2_medkit_cmake`` package
* Build: auto-detect ccache, centralized clang-tidy configuration
* Contributors: @bburda

0.3.0 (2026-02-27)
------------------
* Multi-distro CI support for ROS 2 Humble, Jazzy, and Rolling (`#219 <https://github.com/selfpatch/ros2_medkit/pull/219>`_, `#242 <https://github.com/selfpatch/ros2_medkit/pull/242>`_)
* Contributors: @bburda

0.2.0 (2026-02-07)
------------------
* Initial rosdistro release
* Runtime JSON to ROS 2 message serialization using vendored dynmsg C++ API
* TypeCache - thread-safe caching of ROS type introspection data with shared_mutex
  for read concurrency
* JsonSerializer - bidirectional JSON <-> ROS message conversion via dynmsg YAML bridge,
  including CDR serialization/deserialization for GenericClient/GenericSubscription
* ServiceActionTypes - helper utilities for resolving service and action internal types
  (request/response, goal/result/feedback)
* SerializationError exception hierarchy for structured error handling
* Contributors: Bartosz Burda
