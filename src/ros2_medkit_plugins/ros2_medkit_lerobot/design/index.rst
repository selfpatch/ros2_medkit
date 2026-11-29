ros2_medkit_lerobot
===================

The gateway plugin ``lerobot`` puts each LeRobot that lerobot-medkit watches in the
entity tree, next to the ROS 2 part of the robot.

Data flow
---------

1. ``lerobot-medkit`` (``src/lerobot-medkit``), attached to a LeRobot policy, publishes
   one JSON description of its setup on ``/lerobot_medkit/setup`` (``std_msgs/String``,
   reliable, transient local): the component, its apps, and the node that describes them.
2. The plugin's subscription (on the gateway's node, its executor thread) parses and
   validates it in ``parse_setup()`` and stores it in ``SetupRegistry``, keyed by
   component id.
3. On each entity refresh, ``introspect()`` reads the graph's node names once and
   returns every stored setup as an external component with external apps; an app is
   online while its describing node is in the graph. In ``runtime_only`` mode the
   gateway injects these entities directly.

Why external entities
---------------------

The fault scope (``fault_scope.cpp``) gives an entity its bare id as a reporting source
only when it is external. lerobot-medkit and the example report faults with these ids as
``source_id``, so the faults are listed on the entity they are about, and stay listed
when the LeRobot process is gone (a ROS app's FQN would 404 then).

Threads and bounds
------------------

``SetupRegistry`` holds its map under one mutex: ``update()`` runs on the subscription
callback, ``entities()`` on the refresh path. Nothing else is shared. A description is
bounded before it is parsed (``max_bytes``), and the store by ``max_setups``,
``max_apps`` and ``max_topics``; a description over a bound is ignored whole and the
previous one of that component stays. Rejections are logged once per component and
reason.

Removing a setup
----------------

Nothing removes a setup on its own: a monitor that ends leaves its entities, so its
faults stay reachable. ``DELETE /components/{id}/x-medkit-lerobot`` (``get_routes()``,
on the HTTP thread) calls ``SetupRegistry::remove()``, which checks the describing node
against the graph and erases under the same lock, so a description that arrives at the
same time is either kept or replaces the removed one. A setup whose node runs is refused
(409): its monitor described it once, on a transient local topic, and would not describe
it again. A removed setup is taken out of ``state_file`` and the plugin calls
``notify_entities_changed()`` so the tree drops it at once.
