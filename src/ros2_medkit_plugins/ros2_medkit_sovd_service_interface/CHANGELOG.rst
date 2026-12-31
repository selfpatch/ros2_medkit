^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_sovd_service_interface
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-22)
------------------
* **Breaking:** Built for plugin API version 9. The three entity services (``list_entity_faults``, ``get_entity_data``, ``get_capabilities``) take an ``entity_id`` with no entity type. An id held by more than one entity (an app and a component that share it, for example) is now refused: ``success`` is false and ``error_message`` names the types that hold it. An id held by one entity is answered for that entity by ``list_entity_faults`` and ``get_capabilities``. ``get_entity_data`` is still a stub: it answers ``success`` false with an error message that says it is not implemented yet. To reach each of them, use the REST API, which names the type in its routes (`#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* The plugin module links on macOS (`#878 <https://github.com/selfpatch/ros2_medkit/pull/878>`_)
* Build only: the clang-format check lists the package's sources relative to the package (`#832 <https://github.com/selfpatch/ros2_medkit/pull/832>`_)
* ``list_entity_faults`` answers one ``Fault`` per record in the scope of the entity, with the ``owner`` of the record. ``Fault`` has the new field ``owner``, so ``ListFaultsForEntity`` has a new type hash. Rebuild every client of the service against the new ``ros2_medkit_msgs`` (`#1004 <https://github.com/selfpatch/ros2_medkit/pull/1004>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* Contributors: @ahmedsleem109, @bburda, @idesign0

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* No changes. Version aligned with the rest of the stack

0.7.0 (2026-08-27)
------------------
* A cyclic-subscription request naming a resource path the collection cannot stream is refused instead of being accepted and never delivering
* The sampler declaration stays inside the gateway, so the service interface no longer carries a second copy of it
* Build and test only: the package is instrumented for coverage (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_), and its tests take a DDS domain at run time from the shared allocator (`#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_)
* Contributors: @bburda

0.6.0 (2026-06-22)
------------------
* ``list_entity_faults`` handles a fault ``status`` returned as an object (not just a string), supporting peer-fault aggregation across daisy-chained gateways (`#419 <https://github.com/selfpatch/ros2_medkit/pull/419>`_)
* Contributors: @bburda

0.5.0 (2026-06-08)
------------------
* Initial release - gateway plugin that exposes the medkit entity tree and fault data over standard ROS 2 services, so other ROS 2 nodes can query entities and faults without going through the HTTP API (`#330 <https://github.com/selfpatch/ros2_medkit/issues/330>`_)
* Creates ROS 2 services under a configurable prefix (default ``/medkit``): ``list_entities``, ``list_entity_faults``, and ``get_capabilities``; a ``get_entity_data`` service is also registered but currently returns "not implemented" (use the HTTP REST API for topic data) pending (`#351 <https://github.com/selfpatch/ros2_medkit/issues/351>`_)
* Runs as a gateway MODULE plugin with read-only ``PluginContext`` access to the entity cache and fault manager; implements no provider interfaces
* Shutdown guards and ``noexcept`` destructors reset ROS resources before member destruction to prevent teardown crashes
* Contributors: @bburda, @mfaferek93
