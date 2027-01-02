Tutorials
=========

Step-by-step guides for common use cases with ros2_medkit.

.. toctree::
   :maxdepth: 1

   bringup
   demos/index
   heuristic-apps
   manifest-discovery
   migration-to-manifest
   authentication
   https
   locking
   scripts
   snapshots
   fault-correlation
   docker
   devcontainer
   integration
   attach-existing-stack
   custom_areas
   web-ui
   mcp-server
   openapi
   beacon-discovery
   plugin-system
   linux-introspection
   graph-provider
   triggers-use-cases
   multi-instance

Getting Started
---------------

:doc:`bringup`
   Start the full local stack - gateway, fault_manager and fault bridges - with
   one command, then induce a fault and see it via the API with a black-box bag.

Demos
-----

:doc:`demos/index`
   Walkthroughs for running ros2_medkit with demo systems including
   the built-in sensor demo and TurtleBot3 simulation.

`Offline mission example <https://github.com/selfpatch/ros2_medkit/tree/main/examples/offline_mission>`_
   An inspection robot in a simulated solar farm. Its first guide answers
   `"Is the robot ready?" <https://github.com/selfpatch/ros2_medkit/blob/main/examples/offline_mission/docs/ready.md>`_
   with a check before the mission. The second one answers
   `"Why did it stop?" <https://github.com/selfpatch/ros2_medkit/blob/main/examples/offline_mission/docs/stopped.md>`_
   after a mission that failed in the field.

Discovery Tutorials
-------------------

:doc:`heuristic-apps`
   Use heuristic discovery to automatically map ROS 2 nodes to SOVD Apps
   without any configuration.

Manifest Discovery
------------------

:doc:`manifest-discovery`
   Use YAML manifests to define your ROS 2 system structure with stable IDs,
   semantic groupings, and offline detection.

:doc:`migration-to-manifest`
   Migrate from runtime-only discovery to hybrid mode for better control
   over entity organization.

Basic Tutorials
---------------

:doc:`authentication`
   Configure JWT-based authentication with role-based access control.

:doc:`https`
   Enable TLS/HTTPS for secure communication.

:doc:`locking`
   Use SOVD resource locking to prevent concurrent modification of entity resources.

:doc:`scripts`
   Upload, execute, and manage diagnostic scripts on entities.

:doc:`snapshots`
   Configure snapshot capture for fault debugging.

:doc:`fault-correlation`
   Configure fault correlation for root-cause analysis and noise reduction.

:doc:`docker`
   Deploy ros2_medkit in Docker containers.

:doc:`devcontainer`
   Set up a VS Code development container for ros2_medkit.

Companion Projects
------------------

:doc:`web-ui`
   ros2_medkit_web_ui — A web interface for browsing SOVD entity trees.

:doc:`mcp-server`
   ros2_medkit_mcp — Connect LLMs to your ROS 2 system via MCP protocol.

:doc:`openapi`
   Explore and interact with the gateway's self-describing OpenAPI spec and Swagger UI.

Advanced Tutorials
------------------

:doc:`integration`
   Integrate ros2_medkit with your existing ROS 2 system.

:doc:`attach-existing-stack`
   Point the gateway at a running stack you did not launch (matching RMW,
   domain and distro), including container and web UI setup.

:doc:`custom_areas`
   Customize the entity hierarchy for your robot architecture.

:doc:`beacon-discovery`
   Use topic and parameter beacon plugins to enrich entities with runtime metadata from nodes.

:doc:`plugin-system`
   Extend the gateway with custom plugins for update backends, introspection, and REST endpoints.

:doc:`linux-introspection`
   Enrich discovery with Linux process, systemd, and container metadata.

:doc:`graph-provider`
   Use the ``x-medkit-graph`` vendor extension to monitor per-Function dataflow
   health with frequency, latency, and drop-rate metrics from ``/diagnostics``.

:doc:`triggers-use-cases`
   Set up multi-trigger monitoring scenarios for OTA updates, thermal protection, and fleet diagnostics.

:doc:`multi-instance`
   Federate multiple gateway instances into a single API with peer aggregation.
