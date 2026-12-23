Troubleshooting & FAQ
=====================

Common issues and solutions when using ros2_medkit.

.. contents:: Table of Contents
   :local:
   :depth: 2

Installation Issues
-------------------

**rosdep fails to find packages**

.. code-block:: bash

   ERROR: the following packages/stacks could not have their rosdep keys resolved

Solution: Initialize and update rosdep:

.. code-block:: bash

   sudo rosdep init  # Only needed once
   rosdep update

**Cannot find ros2_medkit packages**

.. code-block:: bash

   Package 'ros2_medkit_gateway' not found

Solution: Source the workspace:

.. code-block:: bash

   source ~/ros2_medkit_ws/install/setup.bash

Gateway Issues
--------------

**Gateway shows no areas or components**

Possible causes:

1. **No other ROS 2 nodes running** - Start some nodes first
2. **Different ROS_DOMAIN_ID** - Ensure all nodes use the same domain
3. **Discovery not complete** - Wait a few seconds and refresh

The gateway logs a one-time **Discovery summary** a few seconds after startup
with the peer node / topic / entity counts. When it sees no application nodes it
also logs a warning that echoes the active ``ROS_DOMAIN_ID``,
``RMW_IMPLEMENTATION`` and ``ROS_LOCALHOST_ONLY`` - check the gateway's console
or logs first, as it names the most likely cause.

Check with:

.. code-block:: bash

   ros2 node list
   ros2 topic list

**"Connection refused" when accessing API**

Possible causes:

1. **Gateway not running** - Check process is active
2. **Wrong port** - Default is 8080 (HTTP) or 8443 (HTTPS)
3. **Localhost binding** - Gateway binds to 127.0.0.1 by default

For network access, set host to 0.0.0.0. Without authentication the gateway
refuses to start on a non-loopback host (see :ref:`protected-mode`), so turn
authentication on or opt out:

.. code-block:: bash

   # authentication on
   MEDKIT_JWT_SECRET=<32+ characters> MEDKIT_CLIENTS=<id>:<secret>:admin \
     ros2 launch ros2_medkit_gateway gateway.launch.py server_host:=0.0.0.0

   # no authentication, trusted network only
   ros2 launch ros2_medkit_gateway gateway.launch.py server_host:=0.0.0.0 \
     allow_unauthenticated_remote:=true

**Gateway exits with "Refusing to start: cannot bind the REST API to <host>:<port>"**

Nothing could listen on that address. The message ends with the reason:

- ``Address already in use``: another live process listens on the same
  address:port (``127.0.0.1:8080`` and ``127.0.0.2:8080`` are different
  addresses), or the wait ended (``(waited N s; no live listener appeared; ...``).
  Find the process (``ss -ltnp``), stop it or change ``server.port``. If
  nothing listens, raise ``server.bind_wait_sec`` (range 0 to 300).
  The wait: when the first bind fails and no live process listens on the address,
  the gateway logs ``is held, and no live listener holds it: closing connections
  of an earlier process, or a socket bound without listening; waiting up to N s``
  and retries, then ``bound after waiting``. This shows mainly on the first start
  after an upgrade from an earlier release (its closed connections stay in
  TIME_WAIT, which normally ends 60 s after the close; a late packet from the old
  peer can extend it, and then the wait ends with exit 1). It also shows when a
  process holds the port without listening; ``ss -tanp`` shows which. A restart of
  this version over its own TIME_WAIT needs no wait.
- ``Cannot assign requested address``: the machine does not own the address.
  Fix ``server.host``. (A kernel with ``net.ipv4.ip_nonlocal_bind`` or
  ``net.ipv6.ip_nonlocal_bind`` set accepts such a bind.)
- ``cannot resolve the host``: the name does not resolve. A bracketed IPv6
  address such as ``[::1]`` is not a bind form; write ``::1``.

**Gateway exits with "Refusing to start: authentication is off"**

``server.host`` is not a loopback address and authentication is off (or on with
``auth.require_auth_for`` ``none``, which the message then says). Do one of:
set ``MEDKIT_JWT_SECRET`` (and ``MEDKIT_CLIENTS``); bind ``127.0.0.1``; or opt out
with ``allow_unauthenticated_remote:=true`` (launch), ``server.allow_unauthenticated_remote: true``
(parameter) or ``MEDKIT_AUTH_DISABLED=1``. A container started with no environment
exits with this message, because the image binds ``0.0.0.0``.

**"Connection reset by peer" or "Empty reply from server" from a container**

.. code-block:: text

   curl: (56) Recv failure: Connection reset by peer
   curl: (52) Empty reply from server

The gateway runs in a container on a bridge network with a published port
(``-p 8080:8080``), ``curl`` inside the container works, and ``curl`` on the host
fails. The gateway listens on the container's loopback: ``bringup.launch.py`` and
``gateway.launch.py`` default to ``server_host:=127.0.0.1``. The startup log shows
the bind address:

.. code-block:: text

   Configuration: REST API at 127.0.0.1:8080, backstop refresh interval: 30000ms

Bind all interfaces inside the container:

.. code-block:: bash

   ros2 launch ros2_medkit_gateway bringup.launch.py server_host:=0.0.0.0 \
     allow_unauthenticated_remote:=true

Drop ``allow_unauthenticated_remote:=true`` and set ``MEDKIT_JWT_SECRET`` and
``MEDKIT_CLIENTS`` to require a login instead. Publish the port as
``-p 127.0.0.1:8080:8080`` to keep the API off the LAN. With ``--network host``
the default bind is enough, because the container shares the host's loopback.
The Docker image's default command already binds ``0.0.0.0``, so it needs
``MEDKIT_JWT_SECRET`` or ``MEDKIT_AUTH_DISABLED=1``.

**Topic data returns empty or timeout**

Possible causes:

1. **Topic has no publishers** - Check with ``ros2 topic info``
2. **Publisher is slow** - Increase timeout in config
3. **Topic type not supported** - Check for custom message types

For idle topics, the gateway returns metadata instantly. If a topic has
publishers but no data, check if messages are actually being published:

.. code-block:: bash

   ros2 topic hz /your/topic

**A write answers 400 with "Data does not fit"**

A ``PUT`` to a data item, or an execution of a service or action, carries JSON
that does not fit the message type. Nothing was published or sent.
``parameters.fields`` names each field and what does not fit it:

.. code-block:: json

   {
     "error_code": "invalid-parameter",
     "message": "Data does not fit std_msgs/msg/Float32: data must be a number, not a string",
     "parameters": {
       "fields": [{"field": "data", "message": "must be a number, not a string"}]
     }
   }

Compare the data with the schema of its type, in ``x-medkit`` of a ``GET`` of
the item or the operation: ``type_info.schema`` for a data item,
``type_info.request`` for a service and ``type_info.goal`` for an action. See
:ref:`message-json` for the rules.

**A custom message type is unknown**

The gateway loads a message type the first time it is used, from the paths of
the environment it was started in. Source the workspace that builds the message
package before starting the gateway, in full (``source install/setup.bash``).
Setting ``AMENT_PREFIX_PATH`` alone is not enough: the type support libraries
are found through ``LD_LIBRARY_PATH``, and the read fails with
``dlopen error: lib<package>__rosidl_generator_c.so``.

Restart the gateway after building a new message package, or after rebuilding
one it has already used: it takes its paths once, at start, and keeps a type it
has loaded.

**Rosbag capture leaves out a topic: "Failed to create subscription"**

.. code-block:: text

   [fault_manager]: Failed to create subscription for '/robot1/follow_path/_action/feedback':
   package 'nav2_msgs' not found, ... Not recording it, and not retrying while its type stays
   nav2_msgs/action/FollowPath_FeedbackMessage

The fault manager records a topic only if it can load the topic's message type,
from the environment it was started in, the same as the gateway above. A
container image or workspace without the robot's message packages (``nav2_msgs``
here) cannot record those topics. The fault manager logs this once per topic and
type and stops trying that topic; the other topics are recorded as usual. In the
``all``, ``auto`` and ``entity`` modes it tries again when the topic's type
changes. In the ``config`` and ``explicit`` modes and with a topic list it gives
up on the topic after 10 s and logs one more warning that lists the topics it
gave up on. A restart of the fault manager tries every topic
again. To record the topic, start the fault manager in an environment that has
the package, the same way as for the gateway above.

**CORS errors in browser**

.. code-block:: text

   Access to fetch blocked by CORS policy

Solution: Configure CORS in gateway params:

.. code-block:: yaml

   cors:
     allowed_origins: ["http://localhost:5173"]
     allowed_methods: ["GET", "PUT", "POST", "DELETE", "OPTIONS"]

Authentication Issues
---------------------

**"Invalid token" error**

Possible causes:

1. **Token expired** - Get a new token or use refresh token
2. **Wrong secret** - Ensure JWT secret matches
3. **Malformed header** - Format must be ``Authorization: Bearer <token>``

**"Insufficient permissions" error**

Check your role has the required permission:

- ``viewer`` - Read only
- ``operator`` - Read + operations + data publish
- ``configurator`` - Operator + configurations
- ``admin`` - Full access

If the role should reach the route, check ``auth.roles.<role>.<METHOD>`` too: a
list narrows the role below its built-in level, and the refusal looks the same
(HTTP 403, ``insufficient_scope``). A gateway that exits at start with a line
naming ``auth.roles`` has a list it cannot honour; see :ref:`role-list-refusals`.

A role with a narrowed list that asks for a topic through an entity and gets
HTTP 404 ``x-medkit-ros2-topic-unavailable`` has asked for a topic that is not
in that entity's own data list. List the entity's data with a token that may
read it, and use an id from the list. In ``runtime_only`` discovery an entry for
an app names the bare node name, and an entry for an area grants nothing
because that mode has no areas.

A role that finds an entity list empty, or an entity missing from it, with
``auth.hide_inaccessible: true`` is shown only what its ``GET`` lists grant and
the way to it (see :ref:`role-view`). List the same entity as ``admin``, then
check that an entry of the role names it, one of its ancestors as a whole
entity, or something below it. An entity that appeared a moment ago is judged
against the entries from its first request. The same goes for a resource missing
from a ``data``, ``operations``, ``configurations`` or ``faults`` list: an entry must
cover its ID. On a component, area or function an entry without a member half
(``.../configurations/gain``) covers ``gain`` in every member, and a configuration list
then asks every member; an entry with a member half (``.../configurations/app:gain``)
covers and asks that member only, and a ``*`` in the member half (``*:gain``) every
member it matches. Member halves are read in ``data``, ``operations`` and
``configurations``, not in ``faults``. A data list there names its items by topic path,
and qualifies one with its member only when two gateways each contribute it, so grant the
topic path to see a topic listed; a grant with a member half lists only such a qualified
copy.

A role that finds operations missing from ``GET /docs``, or paths missing from an
entity's ``/docs``, with ``auth.hide_inaccessible: true`` is described only what it
may use: the main document leaves out the operations no entry of the role can reach
(and every plugin route), a scoped document leaves out the operations the role may
not call there and the paths left with none. Compare with ``admin``'s document of
the same path, and read the role's lists for the method of the missing operation.

**Token refresh fails**

A refresh answers with the same refresh token, which is reused until it
expires or is revoked. A gateway restart drops every refresh record, so
authenticate again after one. With ``auth.max_refresh_tokens_per_client``
reached, a login drops the client's oldest unrevoked refresh token. A login
answered 429 means revoked refresh tokens fill the cap: retry after the
``Retry-After`` seconds. A revocation answered 503 means the client's pool of
revocations for tokens without a login record here is full: retry after the
``Retry-After`` seconds.

TLS/HTTPS Issues
----------------

**"SSL certificate problem"**

For development with self-signed certificates:

.. code-block:: bash

   curl -k https://localhost:8443/api/v1/health

For production, use certificates from a trusted CA.

**"Key does not match certificate"**

Regenerate both certificate and key together:

.. code-block:: bash

   ./scripts/generate_dev_certs.sh ./certs

Docker Issues
-------------

**Container can't discover ROS 2 nodes**

Ensure all containers use the same:

1. Docker network
2. ``ROS_DOMAIN_ID``
3. DDS configuration

For development, try ``network_mode: host``.

**Web UI can't connect to gateway in container**

1. Gateway must listen on ``0.0.0.0``, not ``127.0.0.1``. The image's default
   command does; a launch file needs the argument:

   .. code-block:: bash

      ros2 launch ros2_medkit_gateway bringup.launch.py server_host:=0.0.0.0 \
        allow_unauthenticated_remote:=true

   (or set ``MEDKIT_JWT_SECRET`` and ``MEDKIT_CLIENTS`` instead of the last argument).

2. CORS must allow the UI origin exactly as the browser sends it (scheme, host
   and port): ``http://127.0.0.1:3000`` is not ``http://localhost:3000``. The
   defaults are ``http://localhost:3000`` and ``http://localhost:5173``. Pass
   ``cors_allowed_origins:=<origin>,<origin>`` to the launch file for others; it
   replaces the defaults, so list every origin you need.
3. Port must be published (``-p 8080:8080`` or ``ports`` in docker-compose)

Fault Manager Issues
--------------------

**Faults API returns 503 or empty**

The Faults API requires ``ros2_medkit_fault_manager`` node:

.. code-block:: bash

   ros2 run ros2_medkit_fault_manager fault_manager_node

**Faults not appearing for my component**

Components must use ``ros2_medkit_fault_reporter`` to report faults.
The REST API is read-only for fault status.

.. _graph-provider-pending-troubleshooting:

Graph Provider Issues
---------------------

**Every edge shows "pending" / no metrics**

The ``x-medkit-graph`` metrics model has exactly one source of live data: a
``/diagnostics`` producer whose ``DiagnosticStatus.name`` matches the topic's
fully-qualified name byte-for-byte. With no such producer running, every
edge's ``metrics_status`` stays ``"pending"`` forever - it never transitions
to ``"active"`` or ``"error"`` on its own.

Possible causes:

1. **No ``/diagnostics`` producer is running** - nothing publishes
   ``DiagnosticStatus`` messages for the topic at all.
2. **The producer's monitored-topic list omits this topic** - many producers
   (including the reference ``greenwave_monitor``) resolve their monitored
   topics once at startup and never re-resolve on their own; a topic added
   or renamed afterward is skipped until it is added again (see cause 4).
3. **Name mismatch** - ``DiagnosticStatus.name`` must equal the ROS topic name
   exactly (leading ``/``, no aliasing, no shortened form). Any other string
   never matches, however close.
4. **Producer started before its publishers existed** - a producer that
   resolves its monitored topics once at startup (see cause 2) skips a topic
   that had no live publisher yet. Start it after the publishers, or add the
   topic at runtime if the producer allows it. ``greenwave_monitor`` does,
   through its ``manage_topic`` service:

   .. code-block:: bash

      ros2 service call /greenwave_monitor/manage_topic \
        greenwave_monitor_interfaces/srv/ManageTopic \
        "{topic_name: /my/topic, add_topic: true}"

   The gateway serves the same service as an operation of the
   ``greenwave_monitor`` app:

   .. code-block:: bash

      curl -X POST http://localhost:8080/api/v1/apps/greenwave_monitor/operations/manage_topic/executions \
        -H "Content-Type: application/json" \
        -d '{"parameters": {"topic_name": "/my/topic", "add_topic": true}}'

   It answers ``{"parameters": {"message": "Successfully added topic",
   "success": true}}``; while the topic has no publisher it answers
   ``success: false`` with ``Failed to find type for topic``, so call it again
   once the publisher is up. This is runtime discovery. In ``hybrid`` mode an
   undeclared node is still served like this unless ``unmanifested_nodes:
   ignore`` hides it (see :doc:`/config/manifest-schema`); then declare the
   node as an app in the manifest and use that app's id in the URL. In
   ``manifest_only`` mode the gateway does not serve live services, so use
   ``ros2 service call``.

Check what is actually being published:

.. code-block:: bash

   ros2 topic echo /diagnostics --once

If nothing appears, no producer is running - start one (see
:doc:`/tutorials/graph-provider` for the reference ``greenwave_monitor``
invocation). If a ``DiagnosticStatus`` for the topic IS present but the edge
still reads ``pending``, compare its ``name`` field character-for-character
against the topic's fully-qualified ROS name.

See :doc:`/tutorials/graph-provider` for the full producer contract, and
:doc:`/config/graph-provider` for the freshness/degradation thresholds that
govern the ``active`` / ``error`` states once data does arrive.

Performance Issues
------------------

**Slow response for component data**

Possible causes:

1. **Many topics** - Response time scales with topic count
2. **Slow publishers** - the per-topic timeout applies (declared default 1.0 s,
   2.0 s with the shipped ``gateway_params.yaml``)
3. **Low parallelism** - Increase ``data_provider.max_parallel_samples``

Optimize with:

.. code-block:: yaml

   data_provider:
     max_parallel_samples: 32      # Increase from default 8
   topic_sample_timeout_sec: 0.5   # Decrease from default 2.0

**High CPU usage**

Discovery is graph-event driven (polled every 100 ms), so a stable graph
already incurs near-zero refresh overhead. On a graph with frequent node
churn that does not need to be reflected immediately, raise the safety-backstop
interval above the default ``30000`` to reduce the worst-case forced refresh
rate:

.. code-block:: yaml

   refresh_interval_ms: 60000  # Raise from default 30s if recovery from a
                                # missed graph event can tolerate longer delay.

FAQ
---

**Q: Does ros2_medkit modify my ROS 2 nodes?**

No. ros2_medkit is read-only by default. It discovers existing nodes and
exposes them via REST API. Write operations (publishing, service calls,
parameter changes) only happen when explicitly requested via the API.

**Q: Can I use ros2_medkit with ROS 1?**

No. ros2_medkit requires ROS 2 (Jazzy, Humble, or Lyrical). For ROS 1 systems, consider using
the ``ros1_bridge`` and running ros2_medkit on the ROS 2 side.

**Q: Is ros2_medkit production-ready?**

ros2_medkit is currently suitable for development and testing. For production:

- Enable TLS encryption
- Configure JWT authentication
- Test thoroughly with your specific use case
- Monitor performance under expected load

**Q: How does ros2_medkit compare to rosbridge?**

.. list-table::
   :widths: 30 35 35
   :header-rows: 1

   * - Feature
     - ros2_medkit
     - rosbridge
   * - Protocol
     - REST/HTTP
     - WebSocket/JSON
   * - Discovery
     - Automatic entity hierarchy
     - Topic/service access
   * - Authentication
     - JWT with RBAC
     - None built-in
   * - Fault management
     - Yes
     - No
   * - SOVD compatible
     - Yes
     - No

**Q: Can I extend ros2_medkit with custom endpoints?**

Yes. The gateway plugin framework allows you to add custom REST endpoints via
``GatewayPlugin::get_routes()``. Create a shared library (``.so``) that
implements the ``GatewayPlugin`` base class and configure it in ``gateway_params.yaml``.
See :doc:`/config/server` for plugin configuration details.

**Q: How do I report a bug or request a feature?**

- **Bug reports**: https://github.com/selfpatch/ros2_medkit/issues
- **Feature requests**: https://github.com/selfpatch/ros2_medkit/discussions
- **Discord**: https://discord.gg/6CXPMApAyq

Getting Help
------------

If your issue isn't covered here:

1. **Search existing issues**: https://github.com/selfpatch/ros2_medkit/issues
2. **Ask on Discord**: https://discord.gg/6CXPMApAyq
3. **Open a new issue** with:
   - ros2_medkit version
   - ROS 2 distribution
   - Steps to reproduce
   - Expected vs actual behavior
   - Relevant logs
