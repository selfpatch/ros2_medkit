REST API Reference
==================

The ros2_medkit gateway exposes a RESTful API for interacting with ROS 2 systems.
All endpoints are prefixed with ``/api/v1``.

.. note::

   Entity endpoints (``/components``, ``/apps``) share the same handler implementations.
   The examples use ``/components`` but the same patterns apply to ``/apps``.

.. contents:: Table of Contents
   :local:
   :depth: 2

Client Request Headers
----------------------

Two headers a client may send are read across many endpoints rather than
belonging to one. Both are optional, and both are declared per-operation in the
generated OpenAPI document, so a generated client sees them on exactly the
operations that read them.

``X-Client-Id``
   Identifies the calling client for :doc:`resource locking <locking>`. Read by
   every lock-participating write - those operations also carry
   ``x-medkit-lock-guarded: true`` and declare a ``409``, and
   :ref:`locking-blocked-operations` lists them. While a lock protects an
   entity's collection, only the client holding it may write; every other
   caller, including one that sends no ``X-Client-Id``, is answered ``409``.
   The lock endpoints themselves also read it: ``POST``/``PUT``/``DELETE``
   ``/locks`` require it, and the two ``GET`` routes use it only to fill in the
   ``owned`` field.

   ``DELETE /api/v1/faults`` is the one route that reads it without ever
   answering ``409``; it silently skips faults on entities locked by another
   client and still answers ``204``. Nothing on the response reports the skip -
   ``X-Medkit-Local-Only`` is about aggregated peers, not locks - so re-read the
   entity's faults to see what survived.

   Everything in this entry describes a gateway with ``locking.enabled`` on.
   With it off the header is declared on the ``/locks`` endpoints only, since
   those are the only routes that still read it; see :doc:`locking`.

``X-Medkit-No-Fan-Out``
   Answer from this gateway alone: do not query aggregated peers and do not
   merge their items. Read by the **per-entity** resource-collection list
   endpoints (data, operations, configurations, faults, logs), by
   ``POST .../operations/{operation_id}/executions``, by the global
   ``GET /api/v1/faults`` and by ``GET /api/v1/version-info`` - exactly the
   operations that declare it in the OpenAPI document.

   On ``POST .../executions`` it stops one read: the peers' operations of a
   grouping, which a bare operation id the cache does not hold yet is looked
   up in. With the header such an id is the local ``404``, whether or not a
   peer would have answered. It does not change a start the cache resolves,
   or one with a qualified id.

   The gateway sets it on its own outbound peer requests, which stops
   bidirectional aggregation from recursing **on the routes that check it**.

   **Presence-only.** The value is never read, so ``X-Medkit-No-Fan-Out:
   false`` suppresses fan-out exactly like any other value. The OpenAPI schema
   is a string rather than a boolean for that reason. Omit the header to get
   the aggregated answer.

``X-Medkit-Fan-Out-Visited``
   Read by the global ``GET /api/v1/faults`` only, and set by the gateway on
   its own fan-out of that route: the instance ids of the gateways the request
   has already passed through, comma-separated. Each aggregating gateway
   publishes its id as ``x-medkit-instance-id`` on ``GET /api/v1/health``,
   where its peers read it. A gateway does not ask a peer whose id is on the
   path. A gateway asked anyway answers an empty list, because its faults are
   already in the answer. Any other gateway answers with its own faults and
   those of its peers, adding its id. This is what lets the global list reach
   the end of a chain (A -> B -> C) while two gateways that aggregate each
   other do not ask each other twice. It takes precedence over
   ``X-Medkit-No-Fan-Out``, which the same request also carries. A path of 16
   ids is not extended: the gateway answers for itself and reports its peers
   as ``too-deep``, a peer marked unhealthy as ``unreachable``. Clients do not send it (see :ref:`the fan-out design note
   <aggregation-fan-out>`).

Server Capabilities
-------------------

``GET /api/v1/``
   Get server capabilities and entry points.

   **Example Response:**

   .. code-block:: json

      {
        "name": "ROS 2 Medkit Gateway",
        "version": "0.8.0",
        "api_base": "/api/v1",
        "endpoints": [
          "GET /api/v1/health",
          "GET /api/v1/areas",
          "GET /api/v1/components",
          "GET /api/v1/apps",
          "GET /api/v1/functions",
          "GET /api/v1/faults",
          "..."
        ],
        "capabilities": {
          "discovery": true,
          "data_access": true,
          "operations": true,
          "async_actions": true,
          "configurations": true,
          "faults": true,
          "logs": true,
          "bulk_data": true,
          "cyclic_subscriptions": true,
          "triggers": true,
          "updates": false,
          "authentication": false,
          "tls": false,
          "aggregation": false
        }
      }

   The ``capabilities.aggregation`` flag is ``true`` when the aggregation
   subsystem is enabled on this gateway (i.e. ``aggregation.enabled=true``
   in config, which wires up an ``AggregationManager``). It does NOT
   require peers to be present - a gateway with aggregation enabled but
   zero peers still reports ``true`` and still emits the
   aggregation-only response fields (``peers`` on ``/health``, which may
   be an empty array; ``x-medkit.contributors`` on entities once a peer is
   configured or discovered, which will contain only ``"local"`` until a
   peer contributes). Clients can
   feature-detect those fields using this flag instead of probing for
   field presence. ``warnings`` is **not** one of them: it is served on
   every ``/health`` response regardless of this flag.

``GET /api/v1/version-info``
   Get gateway version and status information.

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "version": "1.0.0",
            "base_uri": "/api/v1",
            "vendor_info": {
              "version": "0.8.0",
              "name": "ros2_medkit"
            }
          }
        ]
      }

``GET /api/v1/health``
   Health check endpoint. Returns HTTP 200 if gateway is operational.

   The body always includes these x-medkit extension fields:

   - ``warnings`` - array of structured operator-actionable warnings,
     empty when there are no active anomalies. Each warning carries
     ``code``, ``message``, ``entity_ids``, ``ros_node_fqns`` and
     ``peer_names``. The three identifier arrays are always present, and a
     code with nothing to say in one of them sends it empty.
     ``entity_ids`` holds addressable SOVD entity ids only - never ROS node
     names, which go in ``ros_node_fqns``. See :doc:`warning_codes` for the
     stable list of codes and what each one fills in.
   - ``warning_schema_version`` - integer contract version for the
     ``warnings`` array. Clients key on this instead of string-matching
     codes. See :doc:`warning_codes` ``Schema versioning``.

   .. note::

      The OpenAPI component for a warning object is named ``HealthWarning``.
      It was ``HealthAggregationWarning`` in earlier releases, renamed when
      warnings stopped being aggregation-specific. The wire shape of the
      object did not change, so ``warning_schema_version`` does not move for
      the rename - but a client regenerated from the OpenAPI document will
      see the generated type change name.

   When aggregation is enabled (``capabilities.aggregation == true`` in
   the root response), the body additionally includes:

   - ``peers`` - array of peer status objects for every configured or
     discovered peer. Each carries ``name``, ``url`` and ``status``
     (``"online"`` or ``"offline"``). A peer is ``"offline"`` until its first
     health check, which runs with the first peer merge right after startup;
     until that merge is done the peer's entities answer ``404``.

   The ``discovery`` object carries a ``linking`` sub-object describing
   how manifest apps were bound to runtime ROS nodes: ``linked_count``,
   ``orphan_count``, ``binding_conflicts``, ``unmanifested_policy`` (the
   configured ``config.unmanifested_nodes`` value) and, when the linker
   produced any, ``warnings`` (an array of strings). It appears only when
   a linker ran, which means hybrid mode **with the runtime layer
   enabled**: ``runtime_only`` and ``manifest_only`` run no linker, and
   neither does a hybrid gateway configured with
   ``discovery.runtime.enabled: false``.

   The ``discovery`` object always carries ``refresh``: ``passes`` (refresh
   passes completed since start) and ``pending`` (true while a graph change
   the gateway has seen waits for its pass). See
   :ref:`waiting-for-a-refresh` for how a client waits on them. An
   aggregator reports its own passes; a peer's are in the peer's ``/health``.

   The body also always includes two subscription-pool vendor-extension
   sections, populated from atomic reads so ``/health`` never blocks even
   when the sampling pool is under load:

   - ``x-medkit-subscription-executor`` - state of the single-writer
     worker that owns the pool's subscription node. Fields:
     ``worker_alive``, ``degraded``, ``queue_depth``,
     ``queue_max_depth_observed``, ``queue_dropped``, ``tasks_completed``,
     ``tasks_failed``, ``last_task_latency_us``, ``max_task_latency_us``,
     ``current_task_age_ms``, ``watchdog_trips``, ``graph_events_received``.
     External monitors (k8s liveness, Docker HEALTHCHECK, systemd watchdog)
     should page on ``degraded == true``.
   - ``x-medkit-data-provider`` - pool-level counters: ``pool_size``,
     ``pool_cap``, ``pool_hits``, ``pool_misses``, ``evictions_total``,
     ``type_change_events``, ``graph_events_received``,
     ``concurrent_cold_waits``.

   See :doc:`/design/ros2_medkit_gateway/ros2_subscription_architecture`
   for the underlying pool design that produces these counters.

   .. note::

      Security: ``/health`` is currently reachable without
      authentication by default (``auth.enabled`` defaults to
      ``false``), and even with auth enabled the endpoint is readable
      by the ``viewer``, ``operator``, and ``configurator`` roles. The
      ``peers`` array enumerates every configured peer's name and URL,
      which reveals deployment topology. This is by design for
      operator observability in trusted LANs, but on shared-infra or
      multi-tenant installs you should front the endpoint with an
      authenticating reverse proxy or restrict the peer-name field to
      admin-gated callers at the ingress.

   **Example Response.** A hybrid gateway with the graph_watchdog plugin
   loaded, two undeclared ROS nodes and ``unmanifested_nodes: error``, captured
   from a running gateway. The gateway's own node and its helper and parameter
   client nodes are not listed. The four ``x-medkit-*`` statistics objects are
   omitted here for length; ``peers`` appears only when aggregation is enabled.

   .. code-block:: json

      {
        "status": "healthy",
        "timestamp": 1795874659925727485,
        "warning_schema_version": 2,
        "warnings": [
          {
            "code": "unmanifested_nodes",
            "message": "2 running ROS node(s) are not declared in the manifest while unmanifested_nodes is set to 'error' (listed in ros_node_fqns). The gateway keeps serving. Declare them in the manifest, or relax the policy to 'warn' or 'ignore'.",
            "entity_ids": [],
            "ros_node_fqns": [
              "/orphan_report_graph_reader",
              "/orphan_report_late_probe"
            ],
            "peer_names": []
          }
        ],
        "discovery": {
          "mode": "hybrid",
          "strategy": "hybrid",
          "refresh": {
            "passes": 42,
            "pending": false
          },
          "pipeline": {
            "layers": ["manifest", "runtime", "graph_watchdog"],
            "total_entities": 48,
            "enriched_count": 0,
            "conflict_count": 0,
            "conflicts": [],
            "id_collisions": 0,
            "filtered_by_gap_fill": 0
          },
          "linking": {
            "linked_count": 0,
            "orphan_count": 2,
            "binding_conflicts": 0,
            "unmanifested_policy": "error"
          }
        }
      }

   With aggregation enabled the body additionally carries ``peers``, and a
   Component announced by more than one peer adds a second warning:

   .. code-block:: json

      {
        "peers": [
          {"name": "peer_b", "url": "http://peer-b:8080", "status": "online"},
          {"name": "peer_c", "url": "http://peer-c:8080", "status": "online"}
        ],
        "warnings": [
          {
            "code": "leaf_id_collision",
            "message": "Component 'ecu-x' is announced by multiple peers (peer_b, peer_c); routing falls back to last-writer-wins which is non-deterministic. Resolve by renaming the Component on one side or by modelling it as a hierarchical parent (declare a child Component with parentComponentId='ecu-x' on the owning peer).",
            "entity_ids": ["ecu-x"],
            "ros_node_fqns": [],
            "peer_names": ["peer_b", "peer_c"]
          }
        ]
      }

Discovery Endpoints
-------------------

Areas
~~~~~

``GET /api/v1/areas``
   List all areas (logical/physical groupings).

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "powertrain",
            "name": "Powertrain",
            "href": "/api/v1/areas/powertrain",
            "x-medkit": {
              "source": "manifest",
              "ros2": {"namespace": "/powertrain"}
            }
          }
        ]
      }

   .. note::

      **ros2_medkit extension:** an Area's ``x-medkit`` carries, each field
      omitted when it has no value:

      - ``source`` - where the Area comes from: ``manifest`` for a manifest
        Area, ``plugin`` for one a discovery plugin introduced, and on a
        gateway with aggregation enabled ``peer:<name>`` for an Area only a
        peer holds (an Area both sides hold keeps the local source, as
        Components do). Served on the list, the detail,
        ``/areas/{area_id}/subareas`` and the resolved ``/apps/{app_id}/belongs-to``
        item. A gateway aggregating this one reads an Area's origin from it, and
        keeps a ``manifest`` Area while this gateway is not answering (see
        :ref:`Peer Refresh Completeness <aggregation-peer-refresh-completeness>`).
      - ``available`` - ``false`` when every gateway that contributes the Area
        is silent and it is in the tree only from a retained declaration;
        omitted otherwise, so absence means reachable. Served wherever
        ``source`` is. Such an Area answers its detail and its structural
        routes (``subareas``, ``components``, ``contains``) here, with 200. The
        collections it serves from its members (``data``, ``operations``,
        ``configurations``, ``faults``, ``logs``) are its members': while a
        member can be reached they are served from the members, each answering
        for itself; when none can, they answer ``504 not-responding``, as the
        members would. The collections the Area holds itself (``triggers``,
        ``bulk-data``) are on the silent peer and answer ``504
        not-responding``. Only reads are served: a write on such an Area
        (``POST``, ``PUT``, ``DELETE``) answers ``504 not-responding``. An Area
        a live gateway also contributes stays available.
      - ``ros2.namespace`` - the ROS 2 namespace the Area maps to.
      - ``parent_area_id`` - the parent of a subarea (detail only).
      - ``contributors`` - the merge inputs on a gateway with aggregation
        enabled (detail only): ``"local"`` for this gateway, ``peer:<name>``
        for each peer.
      - ``missing`` and ``unresolved_component`` - only on a
        ``/apps/{app_id}/belongs-to`` item whose Area cannot be resolved.

      A detail or relationship collection this gateway forwards to the peer
      that serves the entity carries this gateway's ``source`` and
      ``contributors`` for each entity it describes, not the peer's own (which
      name the peer ``"local"``): a peer-only Area's detail says
      ``"contributors": ["peer:<name>"]`` and ``"source": "peer:<name>"``, as
      its list item does and as its retained declaration does while the peer
      is silent. The same holds for Components, Apps and Functions.

``GET /api/v1/areas/{area_id}``
   Get area capabilities and metadata.

   With ``auth.hide_inaccessible`` the entity lists, the relation lists
   (``subareas``, ``components``, ``contains``, ``subcomponents``, ``hosts``,
   ``depends-on``, ``is-located-on``, ``belongs-to``) and the ``capabilities``
   array of every entity type hold only what the caller's role may ``GET``. The
   resource lists (``data``, ``operations``, ``configurations``, ``faults``) of every
   entity type, their ``x-medkit`` member fields and what a peer answers for a remote
   entity are filtered the same way. A collection in which no entry grants a resource
   is ``403`` ``insufficient_scope``. See :ref:`role-view`.

``GET /api/v1/areas/{area_id}/contains``
   List components contained in this area.

``GET /api/v1/areas/{area_id}/components``
   List components in a specific area.

   .. note::

      **ros2_medkit extension:** Areas support resource collections beyond the SOVD spec,
      which only defines them for apps and components. Areas provide ``/data``,
      ``/data-categories``, ``/data-groups``, ``/operations``, ``/configurations``,
      ``/faults``, ``/logs`` (namespace prefix aggregation), read-only ``/bulk-data``,
      and ``/triggers``. See :ref:`sovd-compliance` for details.

Components
~~~~~~~~~~

``GET /api/v1/components``
   List all components with their operations and capabilities.

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "temp_sensor",
            "name": "temp_sensor",
            "href": "/api/v1/components/temp_sensor"
          }
        ]
      }

``GET /api/v1/components/{component_id}``
   Get component capabilities including available resource collections.

   A Component retained from a silent peer (``x-medkit.available: false``)
   answers ``504 not-responding`` (see :ref:`retained-entities`).

   .. note::

      **ros2_medkit extension:** When a component carries an asset-identity
      nameplate - from the manifest ``identity:`` block (see
      :doc:`/config/manifest-schema`) or a protocol device-info read (e.g. the
      OPC UA BuildInfo/DI nameplate) - both the list and detail responses
      include it under ``x-medkit.identity``. Only populated fields are
      emitted (camelCase), ``extra`` holds vendor-specific keys, and
      ``_provenance`` records which source set each field (keys use the
      snake_case field names; ``extra`` entries are prefixed with
      ``extra.``).

   .. code-block:: json

      {
        "id": "plc_runtime",
        "name": "PLC Runtime",
        "x-medkit": {
          "source": "opcua",
          "identity": {
            "manufacturer": "SelfPatch Devices",
            "model": "SPX-1000",
            "serialNumber": "SN-0001-TEST",
            "hardwareRevision": "HW-A2",
            "softwareVersion": "SW-3.4.5",
            "networkEndpoint": "opc.tcp://plc.local:4840",
            "extra": {
              "buildNumber": "build-4567"
            },
            "_provenance": {
              "manufacturer": "opcua",
              "serial_number": "opcua",
              "extra.buildNumber": "opcua"
            }
          }
        }
      }

``GET /api/v1/components/{component_id}/hosts``
   List apps hosted on this component (SOVD 7.6.2.4).

``GET /api/v1/components/{component_id}/depends-on``
   List component dependencies.

Apps
~~~~

``GET /api/v1/apps``
   List all apps discovered by the gateway.

   The set of apps is populated either from the static manifest (manifest or hybrid mode)
   or via heuristic runtime discovery of ROS 2 nodes (see :doc:`/tutorials/heuristic-apps`).
   This endpoint may return an empty list if no apps are discovered or if app discovery is
   disabled in the gateway configuration.

``GET /api/v1/apps/{app_id}``
   Get capabilities for a single discovered app.

   An App retained from a silent peer (``x-medkit.available: false``) answers
   ``504 not-responding`` (see :ref:`retained-entities`).

``GET /api/v1/apps/{app_id}/is-located-on``
   Return the parent component that hosts this app.

   The response follows the standard ``items`` wrapper and returns:

   - ``0`` items when the app has no associated host component
   - ``1`` item when the host component is resolved
   - ``1`` item with ``x-medkit.missing=true`` when the app references a host
     component that cannot currently be resolved

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "temp-sensor-hw",
            "name": "Temperature Sensor",
            "href": "/api/v1/components/temp-sensor-hw"
          }
        ],
        "x-medkit": {
          "total_count": 1
        },
        "_links": {
          "self": "/api/v1/apps/engine-temp-sensor/is-located-on",
          "app": "/api/v1/apps/engine-temp-sensor"
        }
      }

   Unknown apps return ``404 App not found`` with ``parameters.app_id``.

``GET /api/v1/apps/{app_id}/belongs-to``
   Return the area that contains this app via its parent component.

   Per SOVD (ISO 17978-3 §7.6), the corresponding
   ``belongs-to`` URI reference in ``GET /apps/{app_id}`` is only emitted when
   the app has a parent component (i.e. is not standalone). Standalone apps do
   not expose this subresource in HATEOAS and the endpoint will return an empty
   ``items`` collection if called directly.

   The response follows the standard ``items`` wrapper and returns:

   - ``0`` items when the app has no associated host component (standalone app)
   - ``0`` items when the parent component has no assigned area
   - ``1`` item when the area is resolved
   - ``1`` item with ``x-medkit.missing=true`` when the parent component references
     an area that cannot currently be resolved
   - ``1`` item with ``x-medkit.missing=true`` and ``x-medkit.unresolved_component``
     set to the dangling component id when the app references a parent component
     that cannot currently be resolved (manifest broken / component removed)

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "engine",
            "name": "Engine",
            "href": "/api/v1/areas/engine"
          }
        ],
        "x-medkit": {
          "total_count": 1
        },
        "_links": {
          "self": "/api/v1/apps/engine-temp-sensor/belongs-to",
          "app": "/api/v1/apps/engine-temp-sensor"
        }
      }

   Unknown apps return ``404 App not found`` with ``parameters.app_id``.

Functions
~~~~~~~~~

``GET /api/v1/functions``
   List all functions (requires manifest mode or hybrid mode).

``GET /api/v1/functions/{function_id}``
   Get function capabilities.

   .. note::

      **ros2_medkit extension:** a Function's ``x-medkit`` carries
      ``available: false`` on the list and the detail when every gateway that
      contributes it is silent and it is in the tree only from a retained
      declaration (omitted otherwise). Such a Function answers its detail and
      ``/hosts`` here, with 200. The collections it serves from its hosts
      (``data``, ``operations``, ``configurations``, ``faults``, ``logs``) are
      its hosts': while a host can be reached they are served from the hosts,
      each answering for itself; when none can, they answer ``504
      not-responding``, as the hosts would. The collections the Function holds
      itself (``triggers``, ``cyclic-subscriptions``, ``bulk-data``) are on the
      silent peer and answer ``504 not-responding``. Only reads are served: a
      write on such a Function (``POST``, ``PUT``, ``DELETE``) answers ``504
      not-responding``. A Function a live gateway also contributes stays
      available.

``GET /api/v1/functions/{function_id}/hosts``
   List apps that host this function.

``GET /api/v1/functions/{function_id}/x-medkit-graph``
   Get a function-scoped topology snapshot with per-topic metrics and pipeline status.
   Served by the ``ros2_medkit_graph_provider`` plugin. **Requires a real
   ``/diagnostics`` producer** publishing ``DiagnosticStatus`` messages keyed on the
   exact fully-qualified topic name - without one, every edge stays ``"pending"``
   forever. See :doc:`/tutorials/graph-provider` for the full prerequisites and a
   worked walkthrough, and :doc:`/config/graph-provider` for the threshold reference.

``GET /api/v1/x-medkit-watchdog``
   Get the graph watchdog's reliability status: which entities it has observed, which are
   armed (past the bringup-quiesce warmup and therefore eligible to raise), and the cached
   lifecycle state of any managed lifecycle nodes. Served by the
   ``ros2_medkit_graph_watchdog`` plugin. Read-only; it raises nothing and changes nothing.

   The payload carries ``schema_version``, the configured ``warmup_cycles``, the ``tick`` of the
   last successful gate update (0 at each gateway start, then only grows, so a client can wait
   for N watchdog cycles), a global state,
   and a per-entity map. An entity that is present but not yet armed is normal during
   bringup: the watchdog holds every raise until an entity has been continuously present for
   ``warmup_cycles`` ticks, so a joining node does not read as a failure.

   Use it to answer "why has the watchdog not reported anything yet" without reading logs.

   **Example Response:**

   .. code-block:: json

      {
        "x-medkit-graph": {
          "schema_version": "2.0.0",
          "graph_id": "perception_graph-graph",
          "timestamp": "2026-03-08T12:00:00.000Z",
          "scope": {
            "type": "function",
            "entity_id": "perception_graph"
          },
          "pipeline_status": "degraded",
          "bottleneck_edge": "edge-1",
          "topics": [
            {
              "topic_id": "topic-1",
              "name": "/camera/front/image_raw"
            },
            {
              "topic_id": "topic-2",
              "name": "/camera/front/camera_info"
            }
          ],
          "nodes": [
            {
              "entity_id": "camera_front",
              "node_status": "reachable"
            },
            {
              "entity_id": "detector",
              "node_status": "reachable"
            }
          ],
          "edges": [
            {
              "edge_id": "edge-1",
              "source": "camera_front",
              "target": "detector",
              "topic_id": "topic-1",
              "transport_type": "unknown",
              "metrics": {
                "source": "/greenwave_monitor",
                "publisher_count": 2,
                "rate_ambiguous": true,
                "frequency_hz": 12.5,
                "latency_ms": 4.2,
                "drop_rate_percent": 0.0,
                "metrics_status": "active"
              }
            },
            {
              "edge_id": "edge-2",
              "source": "camera_front",
              "target": "detector",
              "topic_id": "topic-2",
              "transport_type": "unknown",
              "metrics": {
                "publisher_count": 1,
                "frequency_hz": null,
                "latency_ms": null,
                "drop_rate_percent": 0.0,
                "metrics_status": "pending"
              }
            }
          ]
        }
      }

   **Field Notes:**

   - ``schema_version``: semver contract on the document's shape and field semantics.
     A minor bump is additive/backward-compatible (new optional field, new enum value a
     tolerant client can ignore); a major bump means an existing field's shape or
     meaning changed and old parsing logic may break.
   - ``pipeline_status``: overall graph state, one of ``healthy``, ``degraded``, ``broken``.
     A graph where every edge is still ``pending`` reads as ``healthy`` - a pipeline
     never observed is not evidence of a broken one. A scoped node that is
     ``unreachable`` makes the status at least ``degraded``: a dead node carries no
     topics and so contributes no edge, but the Function is not healthy while it is down.
   - ``node_status``: per-node reachability, one of ``reachable``, ``unreachable``
   - ``last_seen``: present only on a node whose ``node_status`` is ``unreachable``;
     an ISO 8601 millisecond-precision timestamp of the last introspection cycle
     that saw the app online, when known (omitted for an app that has never been
     seen online). A node whose ``node_status`` is ``unreachable`` always has an
     empty ``topics.publishes``/``topics.subscribes`` list, so it never appears as
     ``source`` or ``target`` of any edge in the same document:

     .. code-block:: json

        {
          "entity_id": "old_lidar_node",
          "node_status": "unreachable",
          "last_seen": "2026-03-08T11:59:42.017Z"
        }

   - ``topic_id`` / ``edge_id``: **positional, not stable.** Assigned by enumeration
     order on every build (``topic-1``, ``topic-2``, ... / ``edge-1``, ``edge-2``, ...)
     and renumbered whenever the topic/edge set changes. Do not persist them or use
     them as a cross-request reference.
   - ``metrics_status``: per-edge telemetry state, one of:

     - ``pending`` - no ``/diagnostics`` sample has ever been merged for this topic
       (permanent until real data arrives)
     - ``active`` - a sample was merged within the freshness window (tracks freshness,
       not field completeness)
     - ``error`` - a sample was merged in the past, but the newest one has been older
       than the freshness window continuously for longer than ``stale_grace_sec``
       (default ``2.0`` s - a single late sample does not flip this immediately; see
       :doc:`/config/graph-provider`)
   - ``error_reason``: present only when ``metrics_status`` is ``error``; the only
     reachable value is ``metrics_stale``
   - ``metrics.source``: the resolved fully-qualified node name that published the
     ``/diagnostics`` message this edge's metrics were last updated from. **Omitted**
     on ``pending`` edges and on any edge whose most recent sample could not be
     attributed to a specific publisher - never a fabricated name or a hardcoded
     vendor literal. With a single ``/diagnostics`` publisher the sample resolves
     on every RMW. Telling several simultaneous ``/diagnostics`` publishers apart
     per sample needs an RMW whose message publisher GID matches the graph endpoint
     GID (``rmw_fastrtps_cpp``); on an RMW without that (e.g. ``rmw_cyclonedds_cpp``)
     a sample from one of several publishers is left unattributed (omitted) rather
     than guessed.
   - ``metrics.publisher_count``: live publisher count on this edge's DATA topic,
     from the ROS graph (independent of ``/diagnostics``). Emitted whenever that
     graph query resolved - even at ``1``, and even while ``metrics_status`` is
     still ``pending`` - and omitted only when the query never ran or came back
     empty (never a fabricated ``0``).
   - ``metrics.rate_ambiguous``: present (``true``) only when ``publisher_count``
     is greater than ``1``. ``frequency_hz`` is a topic-level arrival rate summed
     across every publisher on the topic, so a duplicate or leftover publisher can
     inflate it and mask a genuinely slow pipeline as healthy - this is the
     operator-facing signal that the rate number is suspect. See
     :doc:`/config/graph-provider`'s ``multi_publisher_rate`` setting for the
     policy controlling whether ``frequency_hz`` is still shown (and allowed to
     drive the degraded verdict) once this is true.
   - ``transport_type``: reserved and currently unpopulated. Always the literal
     ``"unknown"``.

   .. note::

      **ros2_medkit extension:** Functions support resource collections beyond the SOVD spec.
      ``/data`` and ``/operations`` aggregate from hosted apps (per SOVD). Additionally,
      ``/configurations``, ``/faults``, ``/logs`` aggregate from hosts, read-only
      ``/bulk-data`` is available, ``/cyclic-subscriptions`` and ``/triggers`` are
      supported, and the vendor resource ``/x-medkit-graph`` exposes a function-scoped
      graph snapshot. See :ref:`sovd-compliance` for details.

.. _member-qualified-ids:

Item Ids and Their Providers
----------------------------

An entity that draws its items from members - an Area, a Function, or a
Component with hosted apps - lists what its members provide. Each listed item
carries the members that contribute it in ``x-medkit.member_ids``, so a caller
can always see where an item came from.

**Ids stay bare.** An item id is the ROS name the member itself uses: the topic
path for ``/data``, the service or action short name for ``/operations``. This
is the ordinary case and it does not change with aggregation - in runtime
discovery every App hangs off the single host Component, so almost every entity
draws from members.

**Except when the id is ambiguous.** When more than one item in the merged
collection carries the same id, each of those copies is addressed with the
member that owns it::

   <member_id>:<item_id>

The split is on the first colon: an entity id is restricted to alphanumerics,
underscore and hyphen and so never contains one, while an item name can.

Ambiguity is decided on the merged collection, after peer fan-out, because that
is where it becomes visible - two gateways each holding one ``calibrate`` both
consider it unique. In practice:

- ``/operations`` - two members exposing one short name at different ROS paths
  are two items with one id, so both are qualified
  (``primary_calibration:calibrate``, ``peer_calibration:calibrate``). So are a
  service on one member and an action on another at one ROS path: each is
  described and run as its own kind under its qualified id.
- ``/data`` - a topic path names one topic however many members publish and
  subscribe to it; those merge into a single item, so the bare path is kept and
  every contributor is named in ``member_ids``. A path is qualified only when
  two gateways each contribute an item under it.

**When one member carries the short name twice.** An operation's wire id is the
last segment of its ROS path, so ``left/calibrate`` and ``right/calibrate`` on
one node are two operations called ``calibrate``. The member half names that
same member for both copies and separates nothing, so those items take the ROS
path, leading slash stripped, as their item half::

   robot/left/calibrate                       # on the App itself
   primary_calibration:robot/left/calibrate   # on an entity that aggregates it

The form is decided per provider: a short name its own provider carries once
keeps that short name, whatever another provider does with the same name. The
split at the first colon is unchanged, because a ROS path carries no colon, and
the path form is the one ``/data`` already uses for a topic.

**A member half from a peer is read through the collision rename.** A peer names
its own leaves as its own tree names them, and an App whose id collided with a
local one is merged here under ``<peer>__<id>`` - so the name the peer sends
names the LOCAL leaf. Items arriving through the peer fan-out are re-attributed
to the id the merge gave their owner, in ``x-medkit.member_ids``, in a
configuration's ``x-medkit.source`` and in the member half of the item id, so
``secondary_gateway__shared_sensor:calibrate`` addresses the peer's copy and
``shared_sensor:calibrate`` the local one. An item of a member the merge left
out, or one the peer never declared, is not listed: no id here addresses it.
A configuration a peer lists bare - its side of the entity has one node - is
qualified with the App the peer names as its owner in the
``x-medkit.parameters`` of its answer, by the id served here
(``remote_calibration:calibration_offset``), because the bare id is served by
the local nodes here. A name holding colons (``ns:gain``) is bare too when the
peer sends no source with it. A peer answer with no ``x-medkit.parameters`` is
qualified with the one App that peer contributes to the entity. An item placed
neither way is not listed, and is named in ``x-medkit.peer_dropped_items``. Through an entity forwarded whole, the member half of a
listed id names the member as it is served here
(``secondary_gateway__shared_sensor:gain``), that id addresses the item, and
the value answered names it the same way.

**Availability on a listed item describes its member.** ``x-medkit.available``
is emitted only as ``false``, and only when the gateway that owns the item is
not answering; absence means the item can be served. An entity declared on this
gateway alone can host a member another gateway runs - no peer contributes the
entity, so its collection fan-out never runs - and that says nothing about the
member. The item is listed as usual, and the request for it is dispatched to the
member's own route.

What this means for a request:

- A bare id that names one item works, on every route. Every client that sends
  the ROS short name keeps working, and it is what the generated OpenAPI
  document describes.
- ``POST /{entity}/operations/{id}/executions`` with a bare id that more than
  one member provides is refused with ``400 invalid-request``, naming the
  qualified form and listing the members in ``parameters.member_ids``. That
  holds for two members that expose one ROS path, each on its own gateway's
  graph: each copy is its member's own operation, listed and documented under
  its qualified id. Running
  whichever member was walked first without saying which one ran is the defect
  this removes. A short name that ONE member carries at two ROS paths is
  refused the same way, listing those paths in ``parameters.ros2_paths``.
  Either refusal carries ``parameters.operation_ids``: the ids that do address
  what collided, as the collection lists them, so the client sends one back
  rather than deriving it.
- A qualified id is accepted on the single-item routes. A member half that
  names no member of the entity is ``404``, and so is an item half that member
  does not provide - which is what tells an absent item apart from an item that
  exists and currently carries no data. A member half followed by nothing names
  no item and is ``404`` as well.
- ``GET /{entity}/operations/{id}`` and
  ``GET /{entity}/operations/{id}/executions`` refuse exactly what the execution
  refuses, with the same body. Reading an operation under an id that names
  several of them would describe one without saying which, and the same id is a
  ``400`` the moment the caller runs it. The collection never offers such an id,
  so only a stale one arrives, and it leaves with ``parameters.operation_ids``.
  An unambiguous bare id reads and lists exactly as before.

Role lists (:ref:`role-lists`) judge an item id on the address it is requested
under, split where the route splits it: ``/configurations`` at the first colon
after a member other than the entity itself, ``/data`` and ``/operations`` at the
first colon on an Area, a Function or a Component that hosts an App. On such an
entity an entry without a member half is compared with the item half and covers
``<member_id>:<item_id>`` for every member of the entity:
``.../configurations/gain`` covers ``app_one:gain``. An entry with a member half
is compared with the whole id and covers that member's id only, not the bare id,
and a ``*`` in the member half covers the id in every member it matches
(``*:gain``). An id that is not split is one name.

Listing the Executions of an Operation
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``GET /{entity}/operations/{id}/executions`` resolves ``{id}`` by the rule
above, so a member-qualified id and a ROS-path id both work, and the answer has
three distinct forms:

- an **action** returns the goals it holds, newest first;
- a **service** returns ``200`` with an empty ``items`` array. A service call
  completes inside its own ``POST`` and leaves no execution resource, so its
  collection exists and is permanently empty. Whether an operation can ever have
  executions is read from ``asynchronous_execution`` on the operation itself;
- an id that names **no operation** is ``404 operation-not-found``, and an
  unknown member half is ``404 resource-not-found`` naming that half - so a typo
  is never answered as an operation that simply has not been run. Either id
  answers the goals started under it that are still tracked instead, as the
  execution routes do, once the action's server or the member's node is gone.

Goals live on the gateway that sent them, so an id naming a peer-owned member is
dispatched to that member's own route exactly as the ``POST`` was. A goal
started through an aggregating entity is therefore listed through it too.

Where a Member-Qualified Request is Served
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

An aggregating entity holds no resources of its own, and its members can belong
to different gateways. A request naming one member is therefore served by the
gateway that owns **that member**, on the member's own entity route:

.. code-block:: text

   POST /api/v1/functions/vehicle_health/operations/peer_calibration:calibrate/executions

is answered, when ``peer_calibration`` belongs to a peer, by

.. code-block:: text

   POST /api/v1/apps/peer_calibration/operations/calibrate/executions

on that peer, and the peer's response is what the client receives. The ROS
service or topic behind the id only exists on the owner's graph, so no other
gateway can answer. A member this gateway owns is served locally exactly as
before. This applies to ``GET`` and ``PUT`` of a single ``/data`` item, to
``POST`` of an ``/operations`` execution, and to ``GET``, ``PUT`` and
``DELETE`` of a single ``/configurations`` item.

**An id needs no member half to reach its owner.** A ``/data`` item one member
provides keeps its bare id - qualification follows ambiguity, not aggregation -
so the bare topic path is the id the collection hands back, and it is dispatched
by the member the tree records as providing that topic:

.. code-block:: text

   GET /api/v1/functions/vehicle_health/data/chassis%2Fbrakes%2Fpressure

is answered, when every member providing ``/chassis/brakes/pressure`` belongs to
one peer, by

.. code-block:: text

   GET /api/v1/apps/pressure_sensor/data/chassis/brakes/pressure

on that peer. A topic a member this gateway runs provides is sampled here,
unchanged; a topic whose providers are spread across gateways names no single
place, and the local graph answers it as before. ``/operations`` resolves a bare
id the same way - the operation is resolved first, and the member owning its ROS
path is where the execution is sent.

``/configurations`` keeps its own id scheme, ``<app_id>:<param_name>``, and the
member half is the app id. Because nothing on the owning gateway is aggregating,
the parameter is addressed there by its bare name:

.. code-block:: text

   PUT /api/v1/functions/vehicle_health/configurations/peer_calibration:calibration_offset

is answered, when ``peer_calibration`` belongs to a peer, by

.. code-block:: text

   PUT /api/v1/apps/peer_calibration/configurations/calibration_offset

so the value comes from - and the write lands on - the ROS node that actually
declares the parameter. ``GET /{entity}/configurations`` is unaffected: peer
parameters reach that listing through the collection fan-out, and the ids it
offers are the ids the single-item routes accept.

A member half is recognised when the text before the first colon names a member
of the addressed entity. How many ROS nodes this gateway resolves for that
entity does not enter into it, because a member another gateway runs reports no
ROS binding here and so resolves none: an aggregating entity whose members are
all peer-owned resolves nothing at all, and one that resolves a single local
node can still have peer-owned members beside it. Both take
``<app_id>:<param_name>`` exactly as an entity with several local nodes does.

A prefix naming no member is part of the parameter name, which is what keeps a
parameter whose own name contains a colon addressable, and an entity's own id is
never read as a member half of itself.

Reachability is decided before anything is forwarded. A member retained while
its gateway is silent answers ``504 not-responding`` naming the member (see
:ref:`retained-entities`) rather than a ``502`` from a connection that could not
be made.

``X-Medkit-No-Fan-Out`` does not change this. The header bounds the collection
fan-out that merges peer items into a listing; a request naming one member
already names its owner, so it is one hop and is answered by that owner whether
or not the header is present.

Ambiguity is a property of the declared tree, not of who is reachable right
now. A peer's declared operations are held locally, so the same request gets
the same answer whether or not that peer is currently answering, and deciding
it costs no network call. It cannot be changed by anything a client sends.

.. _retained-entities:

Entities of a Silent Peer
~~~~~~~~~~~~~~~~~~~~~~~~~

When a peer stops answering, the entities it **declared in its manifest** are
retained and marked unavailable; the ones it merely discovered from its live
ROS graph disappear, because nothing can observe that graph any more. A
retained entity:

- stays listed and stays addressable, so the tree does not change shape when a
  link drops;
- reports ``x-medkit.available: false``, and an App also
  ``x-medkit.is_online: false``;
- keeps the operations it last reported. They stay listed on the aggregating
  entity, each marked ``x-medkit.available: false``, and they still count
  towards ambiguity - so an id that two members provide stays qualified and its
  bare form stays refused whether or not either member is answering. A response
  that suppressed fan-out (``X-Medkit-No-Fan-Out``) omits peer-owned items,
  because the peers were never asked, but still qualifies what it does list;
- answers a request addressed to it with ``504`` and the SOVD standard code
  ``not-responding``, naming the member - rather than being forwarded to the
  silent peer and surfacing as a ``502``, or falling through to a local read
  that returns ``200`` with an empty body. An App or a Component answers so for
  every request but its lifecycle status, which reads ``notReady``. An Area or
  a Function answers its detail and its structural routes with ``200``, and a
  read of a collection its members serve is answered by those members; the
  collections it holds itself and every write answer ``504`` (see the
  ``x-medkit`` notes under ``GET /api/v1/areas`` and
  ``GET /api/v1/functions/{function_id}``).

``/health`` is unchanged: the peer itself is listed there with
``status: "offline"``. Availability of an entity and health of a peer are
separate questions and are reported separately.

``x-medkit.available`` is emitted **only when false**, so an absent field means
the entity is reachable. An aggregating gateway reads the field back off its
peers with that same default, which is what carries the fact past one hop: in a
chain ``A <- B <- C``, ``B`` marks ``C``'s declared entities unavailable when
``C`` goes quiet, and ``A`` reports them the same way. An App also carries
``x-medkit.is_online``; a Component has no second signal, so for a Component
this field is the only one.

.. note::

   ``/configurations`` predates this rule and keeps its own: on an entity whose
   parameters come from more than one node, **every** parameter id is
   ``<app_id>:<param_name>``, and a bare id is refused on write. Its items carry
   ``x-medkit.source`` (a single app id), not ``member_ids``. The node count
   decides which ids the listing OFFERS; which ids it ACCEPTS is decided by the
   member set, so the qualified form works on an entity whose members are all
   peer-owned too. See :ref:`configuration-endpoints`.

Data Endpoints
--------------

Read and publish data from ROS 2 topics. Item ids follow
:ref:`member-qualified-ids`.

``GET /api/v1/components/{id}/data``
   Read all topic data from an entity.

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "name": "temperature",
            "data_id": "powertrain%2Fengine%2Ftemperature",
            "type": "std_msgs/msg/Float64",
            "value": {"data": 85.5},
            "timestamp": "2025-01-15T10:30:00Z"
          }
        ],
        "x-medkit": {
          "entity_id": "temp_sensor",
          "total_count": 1
        }
      }

``GET /api/v1/components/{id}/data/{topic_path}``
   Read specific topic data. Topic path is URL-encoded (``/`` → ``%2F``).

   - **403:** ``insufficient_scope`` for a role whose role list
     (:ref:`role-lists`) does not name this topic. An entry for a topic is
     matched against the whole topic path, so ``/apps/x/data/battery`` does not
     open ``battery/cell/voltage``, and one decision holds for every spelling of
     the same topic (leading ``/``, ``%2F``, trailing ``/``). Without
     ``auth.hide_inaccessible`` the collection ``/apps/x/data`` needs an entry
     of its own. With it, the entry on the topic also opens the collection,
     which then lists only the topics the role may read (:ref:`role-view`).

   **Example:**

   .. code-block:: bash

      curl http://localhost:8080/api/v1/components/temp_sensor/data/powertrain%2Fengine%2Ftemperature

``PUT /api/v1/components/{id}/data/{topic_path}``
   Publish to a topic.

   - **Content-Type:** application/json
   - **Body:** ``type`` (the message type, ``package/msg/Type``) and ``data``
     (the message, as in :ref:`message-json`)
   - **200:** Message published successfully
   - **400:** Invalid body or message type format (``invalid-request``,
     ``invalid-parameter``), or ``data`` does not fit the type
     (``invalid-parameter``, fields listed in ``parameters.fields``); nothing
     is published
   - **401:** Unauthorized (when auth enabled)
   - **403:** ``insufficient_scope`` for a role whose role list does not name
     this topic, as for ``GET``.
   - **404:** A role with a narrowed role list (:ref:`role-lists`) may only
     address topics in the entity's own data list; any other topic answers
     ``x-medkit-ros2-topic-unavailable``. The same holds for ``GET``.

   **Example:**

   .. code-block:: bash

      curl -X PUT http://localhost:8080/api/v1/components/brake_actuator/data/chassis%2Fbrakes%2Fcommand \
        -H "Content-Type: application/json" \
        -d '{"type": "std_msgs/msg/Float32", "data": {"data": 50.0}}'

.. _message-json:

Message JSON
~~~~~~~~~~~~

A ROS 2 message reads as a JSON object with one key per field of its type. Each
value has the JSON type of the field's type, whatever the value looks like:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Field type
     - JSON
   * - ``bool``
     - ``true`` or ``false``
   * - ``int8`` to ``int64``, ``uint8`` to ``uint64``, ``byte``, ``char``
     - integer, exact for all 64 bits; ``byte`` and ``char`` from 0 to 255
   * - ``wchar``
     - integer from 0 to 65535, the UTF-16 code unit. ROS 2 tools in Python
       show a ``wchar`` as a one-character string; here it is a number.
   * - ``float32``, ``float64``
     - number, with a fraction also when the value is whole (``1.0``). NaN and
       infinity have no JSON number and read as the strings ``".nan"``,
       ``".inf"`` and ``"-.inf"``.
   * - ``string``, ``wstring``
     - string, also when the text is ``"123"`` or ``"true"``
   * - ``T[N]``, ``T[<=N]``, ``T[]``
     - array; an empty array is ``[]``
   * - a message type
     - object

The same rules hold for service and action responses, the ``default_value``
template in ``x-medkit.type_info``, and the topic data captured with a fault.

``x-medkit.type_info.schema`` is a JSON Schema of the type, with its limits:
``minimum`` and ``maximum`` for each integer type, ``maxLength: N`` for
``string<=N``, ``maxItems: N`` for ``T[<=N]``, and ``minItems: N`` and
``maxItems: N`` for ``T[N]``, ``exclusiveMinimum`` and ``exclusiveMaximum`` for
``float32`` (the bound below), and ``additionalProperties: false`` on each
message object. ROS 2 counts the ``N`` of ``string<=N`` in bytes of UTF-8
(``wstring<=N`` in UTF-16 code units), so text outside ASCII reaches the limit
with fewer than ``N`` characters. An operation has one schema per message of
its type: ``type_info.request`` and ``type_info.response`` for a service, and
``type_info.goal``, ``type_info.result`` and ``type_info.feedback`` for an
action.

A write (``PUT`` of a data item, the ``parameters`` of a service or action
execution) follows the same rules, and is checked against the type before
anything is published or sent:

- Each key is a field of the type. A field left out keeps its default value.
- Each value has the JSON type of its field, as in the table above. ``"5"`` is
  not a number and ``1`` is not a boolean. A whole number written as a float
  (``2.0``) is accepted for an integer field, and an integer for a float field.
- An integer is within the range of its type (``uint8``: 0 to 255). A
  ``float32`` rounds to a finite ``float32``: its magnitude is below
  2\ :sup:`128` − 2\ :sup:`103` (about ``3.4028236e+38``), so ``FLT_MAX`` as a read
  gives it (``3.40282347e+38``) is accepted. ``".nan"``, ``".inf"`` and
  ``"-.inf"`` are accepted for a float field.
- ``string<=N`` has at most ``N`` bytes, ``wstring<=N`` at most ``N`` UTF-16
  code units, ``T[<=N]`` at most ``N`` items, and ``T[N]`` exactly ``N`` items.
- ``null`` is not a value of any field.
- The message itself is an object. The ``parameters`` of an execution may be
  left out (or ``null``) for a request or goal with every field at its default;
  ``[]`` is not an object and is refused.

Data that does not fit answers ``400`` with ``error_code: invalid-parameter``.
``parameters.fields`` lists each field that does not fit (at most 20), by its
path from the message; a ``field`` of ``""`` is the message itself (``[]`` for
``parameters``):

.. code-block:: json

   {
     "error_code": "invalid-parameter",
     "message": "Data does not fit custom_msgs/msg/Command: mode is not a field of custom_msgs/msg/Command; targets[1].speed is 300, outside uint8 (0 to 255)",
     "parameters": {
       "fields": [
         {"field": "mode", "message": "is not a field of custom_msgs/msg/Command"},
         {"field": "targets[1].speed", "message": "is 300, outside uint8 (0 to 255)"}
       ]
     }
   }

``message`` names the fields in one line of at most 512 bytes: control
characters in a field (a key sent by the client) are escaped, a newline as
``\n``, and a longer text is cut and ends in ``...``. ``parameters.fields`` is
complete and holds each field as it was sent.

Operations Endpoints
--------------------

Execute ROS 2 services and actions. Operation ids follow
:ref:`member-qualified-ids`: a short name that only one member exposes is used
bare, one that several expose is addressed ``<member_id>:<operation>``, and one
that a single member exposes at two ROS paths is addressed by the path itself,
without its leading slash.

List Operations
~~~~~~~~~~~~~~~

``GET /api/v1/components/{id}/operations``
   List all operations (services and actions) for an entity.

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "calibrate",
            "name": "calibrate",
            "type": "service",
            "service_type": "std_srvs/srv/Trigger",
            "schema": {
              "request": {},
              "response": {"success": "bool", "message": "string"}
            }
          },
          {
            "id": "long_calibration",
            "name": "long_calibration",
            "type": "action",
            "action_type": "example_interfaces/action/Fibonacci",
            "schema": {
              "goal": {"order": "int32"},
              "result": {"sequence": "int32[]"},
              "feedback": {"partial_sequence": "int32[]"}
            }
          }
        ],
        "x-medkit": {
          "entity_id": "calibration",
          "total_count": 2
        }
      }

``GET /api/v1/components/{id}/operations/{operation_id}``
   Get operation details and schema.

Execute Operations
~~~~~~~~~~~~~~~~~~

``POST /api/v1/components/{id}/operations/{operation_id}/executions``
   Execute an operation (service call or action goal).

   - **Content-Type:** application/json
   - **200:** Service call completed (sync)
   - **202:** Action goal accepted (async)
   - **400:** Invalid input. ``parameters`` that do not fit the service request
     or action goal type are ``invalid-parameter``, with the fields in
     ``parameters.fields`` (see :ref:`message-json`); nothing is sent.
   - **404:** Operation not found. Through a grouping entity the listing can
     offer a peer member's operation before this gateway's cache holds it, so
     such a start goes to that member, which answers the ``404`` itself,
     naming its own entity. A qualified id goes to the member it names, unless
     the cache already holds an operation of that name under that member (its
     own, or one of an app the named component hosts). A bare id goes to the
     one member the peers list it under, read from them only on that miss and
     not with ``X-Medkit-No-Fan-Out``: a bare id the cache resolves starts the
     cached operation, even when a peer has listed another copy since the last
     refresh. A bare id two members list is ``400``, as it is when the cache
     holds both. An id whose member half is followed by nothing
     (``{member}:``) is ``404``, naming the grouping.
   - **504:** The backing endpoint did not answer in time (``not-responding``).
     Through a grouping, also a bare id the cache does not hold whose lookup a
     peer contributing the grouping did not answer: it may list the id too, so
     nothing is started. ``parameters.failed_peers`` names the peers. A
     qualified id still goes to its member.

   **Service Example (synchronous):**

   .. code-block:: bash

      curl -X POST http://localhost:8080/api/v1/components/calibration/operations/calibrate/executions \
        -H "Content-Type: application/json" \
        -d '{}'

   **Action Example (asynchronous):**

   .. code-block:: bash

      curl -X POST http://localhost:8080/api/v1/components/calibration/operations/long_calibration/executions \
        -H "Content-Type: application/json" \
        -d '{"order": 10}'

   **Action Response (202 Accepted):**

   .. code-block:: json

      {
        "id": "abc123-def456",
        "status": "running"
      }

   The ``202`` carries a ``Location`` header naming the new execution. It is
   the request path plus the execution id, so it stays inside the collection
   the caller addressed: a POST to ``/api/v1/functions/powertrain/...`` is
   answered with a ``/api/v1/functions/powertrain/...`` execution URI, never a
   ``/components/`` one. The exception is a POST that a grouping entity
   dispatches to a member a peer gateway owns: it is answered with the
   member's own route, ``/api/v1/apps/{member}/operations/.../executions/{id}``
   for an app, ``/api/v1/components/{member}/operations/.../executions/{id}``
   for a component.

``GET /api/v1/components/{id}/operations/{operation_id}/executions``
   List all executions for an operation. Available on every entity type that
   lists the operation - areas, components, apps and functions. Actions return
   the goals started through this entity; a service returns an empty ``items``
   array, because a service call leaves no execution resource behind. An id
   naming no operation is ``404``, unless goals started under it are still
   tracked: while an action's server is gone, or its node is, and with it the
   app that runtime discovery made for it, the list answers those goals, newest
   first, as the execution routes below do - also when the entity left the
   cache while an entity of another type holds its id.

``GET /api/v1/components/{id}/operations/{operation_id}/executions/{execution_id}``
   Get execution status and result.

   Executions belong to the entity they were started on. Reading, updating or
   cancelling one through a different entity's URI answers ``404`` even when
   the execution id exists, and the listing above shows an entity only the
   executions started through it. The same action reached through two entities
   (an app and the function that aggregates it) therefore keeps two separate
   execution collections. An entity is its type and its id: an area and a
   function that share an id are two entities, and an execution started
   through ``/areas/{id}`` answers ``404`` through ``/functions/{id}``. Through
   a grouping entity, a qualified operation id (``{member}:{operation}``) also
   reaches the executions started on that member, an app or a component of the
   grouping by its own type. An execution belongs to its operation too: it
   answers only under an id that names the operation it was started under, by
   its name, its ROS path, or qualified by the member that holds it, and
   ``404`` under any other, even on the entity it was started through. This
   holds while the operation's server is gone, so its status and a cancel stay
   answerable there, under a qualified id as well: the member that holds the
   operation is recorded when the execution is started. A grouping that
   forwards a start to a peer member records that member too, with its peer
   and its id there, and the status, stop and cancel of the execution follow
   that record before the operations the cache lists: the bare id keeps
   reaching the execution while a second member carries the same id, or after
   the id moved to another member, and so does the qualified one after the
   member itself left this gateway's cache, as a runtime peer's app does with
   its node - also through a component that lost its last app. The list by the
   bare id goes to that member when the cache no longer lists the operation
   and every goal the grouping started under the id went to it. While two
   members carry the bare id, the list by it is ``400 invalid-request``, as
   the start is, and each member's goals are listed under its qualified id;
   after the id moved, the list by it is the new member's.

   **Example Response (completed action):**

   .. code-block:: json

      {
        "status": "completed",
        "capability": "execute",
        "parameters": {"sequence": [0, 1, 1, 2, 3, 5, 8, 13, 21, 34]},
        "x-medkit": {
          "goal_id": "abc123def456789a0b1c2d3e4f506172",
          "ros2_status": "succeeded",
          "ros2": {
            "action": "/powertrain/engine/long_calibration",
            "type": "example_interfaces/action/Fibonacci"
          }
        }
      }

   ``status`` carries the SOVD execution status and is one of ``pending``,
   ``running``, ``completed``, ``failed``. ``parameters`` carries the action's
   most recent feedback.

   .. note::

      **Reading the outcome of a cancel.** ``status`` cannot express it on its
      own: a cancelled goal and a goal that failed by itself both render as
      ``failed``, and a goal that is still cancelling renders as ``running``.
      ``x-medkit.ros2_status`` carries the underlying ROS 2 goal state
      verbatim - ``accepted``, ``executing``, ``canceling``, ``succeeded``,
      ``canceled``, ``aborted`` - and is the field to read when a
      ``DELETE``/``PUT``-stop answered ``504`` and the outcome has to be
      established by polling.

``PUT /api/v1/components/{id}/operations/{operation_id}/executions/{execution_id}``
   Send a control command to a running execution. ROS 2 actions implement the
   SOVD ``stop`` capability (mapped to action cancel):

   .. code-block:: json

      {"capability": "stop"}

   - **202:** Stop accepted - the goal is cancelling; ``Location`` points at
     the execution status resource. Also returned when the cancel response
     was lost but the action's status stream already shows the goal
     cancelling.
   - **400:** The action server rejected the stop
     (``x-medkit-ros2-action-rejected``, ``return_code`` 1-3), or the
     capability is unsupported (``freeze`` / ``reset`` / unknown -
     ``invalid-parameter``)
   - **404:** Execution not found
   - **409:** ``execute`` on an already-running execution
     (``precondition-not-fulfilled``)
   - **500:** Transport failure while sending the cancel
     (``x-medkit-ros2-action-unavailable``)
   - **503:** Cancel service not available - the action server is gone
     (``x-medkit-ros2-action-unavailable``)
   - **504:** No response from the action server within the cancel budget and
     the status stream does not show the goal cancelling: the outcome is
     unknown - poll the execution status resource (``not-responding``)

``DELETE /api/v1/components/{id}/operations/{operation_id}/executions/{execution_id}``
   Cancel a running execution.

   - **204:** Execution cancelled. Also returned when the cancel response was
     lost but the action's status stream already shows the goal cancelling.
   - **400:** The action server answered and rejected the cancel
     (``x-medkit-ros2-action-rejected``, ``return_code`` 1-3). Note
     ``return_code`` 2 means the *action server* no longer knows the goal
     while the gateway still tracks it - the request will not start
     succeeding on retry.
   - **404:** Execution not found - the *gateway* no longer tracks it
     (``resource-not-found``)
   - **500:** Transport failure while sending the cancel
     (``x-medkit-ros2-action-unavailable``)
   - **503:** Cancel service not available - the action server is gone
     (``x-medkit-ros2-action-unavailable``)
   - **504:** No response from the action server within the cancel budget and
     the status stream does not show the goal cancelling: the outcome is
     unknown - poll the execution status resource (``not-responding``)

.. note::

   **Executions on an aggregate.** ``GET``, ``PUT`` and ``DELETE`` on a single
   execution resolve the operation id in the route to the member that owns it
   and are dispatched to that member's gateway, exactly as ``POST`` and the
   executions listing are - a goal lives on the gateway that sent it. So every
   id the listing hands out is addressable through the same path it was listed
   under, and the ``Location`` a dispatched ``PUT`` or ``POST`` returns names
   the member's own route, which this gateway resolves to the same member. An
   operation id the cache no longer resolves still reaches the member that
   holds the execution: the member a qualified id names, or for a bare id the
   member the grouping forwarded the start to. Any other operation id that does
   not resolve to exactly one owned operation is answered locally, keyed on the
   execution id alone, so a locally-owned execution is unaffected and an id
   naming no goal still gets ``404``. A member whose
   gateway is silent answers ``504 not-responding`` before anything is
   forwarded.

.. note::

   **Cancel budget.** Both routes above are bounded by
   ``service_call_timeout_sec`` (default 10 s, clamped to 1-3600; see
   :doc:`../config/server`) plus up to 2 s spent discovering the action's
   cancel service, so the worst case a client should allow is
   ``service_call_timeout_sec + 2 s``. Configuring a budget shorter than that
   discovery wait does not shorten the discovery wait - a cancel issued before
   the cancel service has been discovered still spends up to 2 s there before
   the response wait starts.

Lifecycle Endpoints
-------------------

Read the lifecycle status of an entity and request lifecycle transitions.
Available for apps and components only.

Lifecycle control is delegated to a ``LifecycleProvider`` registered by a
substrate-owning plugin (ROS 2 lifecycle nodes, process/container/systemd, host
reboot). When no provider is registered for the entity, the status read returns
a value derived from runtime state and the transitions return ``501``.

Read Status
~~~~~~~~~~~

``GET /api/v1/apps/{app_id}/status``

``GET /api/v1/components/{component_id}/status``
   Return the current lifecycle status of the entity.

   The response ``status`` is ``ready`` or ``notReady``. Each supported
   transition is advertised as a URI field (``start``, ``restart``,
   ``force-restart``, ``shutdown``, ``force-shutdown``), present only when the
   entity's provider supports it. Without a provider, status is derived from
   runtime state (an App is ``ready`` while its node is online; the host
   Component is ``ready`` while reachable, any other Component is ``ready`` while
   at least one hosted App is online) and no transition URIs are returned.

   An App or Component retained from a silent peer (``x-medkit.available:
   false``) answers ``{"status": "notReady"}`` with no transition URIs, from
   what it declared; a transition request for it answers ``504
   not-responding``.

   - **200:** Lifecycle status
   - **404:** Entity not found

   .. code-block:: json

      {
        "status": "ready",
        "restart": "/api/v1/apps/temp_sensor/status/restart"
      }

Request Transition
~~~~~~~~~~~~~~~~~~~

``PUT /api/v1/apps/{app_id}/status/{transition}``

``PUT /api/v1/components/{component_id}/status/{transition}``
   Request a lifecycle transition. ``{transition}`` is one of ``start``,
   ``restart``, ``force-restart``, ``shutdown``, ``force-shutdown``. The call is
   asynchronous: it returns on acceptance and the client polls the status read.

   RBAC: ``start`` / ``restart`` / ``force-restart`` require the ``operator``
   role; the destructive ``shutdown`` / ``force-shutdown`` require
   ``configurator``.

   - **202:** Transition accepted (the ``Location`` header points to the status URI)
   - **403:** Two different refusals share this status. The auth middleware
     rejects a caller without the role above, ahead of the handler, in the
     RFC 6749 shape (``{"error": "insufficient_scope", ...}``). The lifecycle
     provider rejects the transition itself in the SOVD shape
     (``{"error_code": "insufficient-access-rights", ...}``). Read
     ``error`` vs ``error_code`` to tell them apart.
   - **404:** Entity not found
   - **409:** A precondition was not fulfilled (``precondition-not-fulfilled``)
   - **501:** No lifecycle provider is registered for the entity (``not-implemented``)
   - **504:** The entity is retained from a silent peer (``not-responding``)

   .. code-block:: bash

      curl -X PUT http://localhost:8080/api/v1/apps/temp_sensor/status/restart

.. _configuration-endpoints:

Configurations Endpoints
------------------------

Manage ROS 2 node parameters.

.. note::

   Parameter ids do not follow :ref:`member-qualified-ids`. On an entity backed
   by more than one node every parameter id is ``<app_id>:<param_name>``,
   whether or not that name is ambiguous, and a bare id is refused on ``PUT``
   and ``DELETE`` with ``400 invalid-request``. ``GET`` accepts the bare form
   and returns the first node that answers. Items carry the owning app in
   ``x-medkit.source``.

   The ``<app_id>`` half is a member id, so ``GET``, ``PUT`` and ``DELETE`` of a
   qualified id are served by the gateway that owns that app, on its own
   ``/apps/{app_id}/configurations/{param_name}`` route. See
   :ref:`member-qualified-ids` for the dispatch and its ``504`` case. The
   qualified form is accepted on any entity that has the named member, including
   one whose members are all peer-owned and one that runs a single node of its
   own - the ids the listing offers are unchanged in either case.

``GET /api/v1/components/{id}/configurations``
   List all parameters for an entity.

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "publish_rate",
            "name": "publish_rate",
            "type": "double"
          },
          {
            "id": "sensor_id",
            "name": "sensor_id",
            "type": "string"
          }
        ],
        "x-medkit": {
          "entity_id": "temp_sensor",
          "total_count": 2
        }
      }

``GET /api/v1/components/{id}/configurations/{param_name}``
   Get a specific parameter value.

``PUT /api/v1/components/{id}/configurations/{param_name}``
   Set a parameter value.

   - **Content-Type:** application/json
   - **200:** Parameter updated
   - **400:** Invalid value - the node rejected it, or it cannot be converted to
     the parameter's type at all (e.g. a mixed-type array, or a JSON ``null``:
     a ROS parameter has no null value). Both are the caller's body, so both
     are ``400``, never ``500``.
   - **403:** The parameter is read-only
   - **404:** Parameter not found

   The gateway reads the parameter's current value and its descriptor before the
   write. The JSON value is converted to the current value's type (``1.5`` to the
   integer ``1``, a string other than ``"true"`` or ``"1"`` to ``false``, any value
   to a string when the current value is one), except for a parameter whose
   descriptor allows dynamic typing: that one is sent with the JSON's own type
   (``1.5`` as a double, an array of numbers with a float among them such as
   ``[1, 2.5]`` as a ``double[]``), so the node checks what the client sent. A
   ``null`` is refused with ``400`` for every parameter before anything is sent.
   An empty array has no type of its own: on such a
   parameter it keeps the current type when that is an array type (``[]`` on an
   ``int[]`` stays ``int[]``, on a ``byte[]`` stays ``byte[]``), and is an empty
   ``string[]`` otherwise.
   A rejection answers ``403`` when the descriptor says the
   parameter is read-only, and ``400`` otherwise, whatever the node's reason says.
   When the descriptor cannot be read, a reason that contains "read-only" or
   "read only" answers ``403``. The gateway's own parameters follow the same
   rule, for example the read-only ``plugins.<name>.path``.

   **Example:**

   .. code-block:: bash

      curl -X PUT http://localhost:8080/api/v1/components/temp_sensor/configurations/publish_rate \
        -H "Content-Type: application/json" \
        -d '{"data": 20.0}'

``DELETE /api/v1/components/{id}/configurations/{param_name}``
   Reset parameter to default value.

``DELETE /api/v1/components/{id}/configurations``
   Reset all parameters to default values.

   - **204:** every member of the entity was reset
   - **207:** some were not, and the body names each one

   This gateway resets a parameter by calling the parameter service on its own
   ROS graph, so a member another gateway runs is not reset by this request. Such
   a member is listed in the ``207`` body with ``success: false`` and an error
   naming the gateway that owns it, so a caller is never told a reset covered
   parameters it did not reach. Reset it on that gateway, through the member's
   own ``/apps/{app_id}/configurations`` route.

   .. code-block:: json

      {
        "entity_id": "vehicle_health",
        "results": [
          {
            "node": "/powertrain/engine/calibration",
            "app_id": "primary_calibration",
            "success": true,
            "details": {"reset_count": 2, "failed_count": 0}
          },
          {
            "app_id": "peer_calibration",
            "success": false,
            "error": "Not reset here: 'peer_calibration' is owned by gateway 'secondary_gateway'. Reset it on that gateway, through its own /apps/peer_calibration/configurations route."
          }
        ]
      }

   ``details`` carries the per-parameter outcome of the nodes this gateway did
   reset, including on an entry that failed - a partial reset names the
   parameters it could not restore.

Resource Locking
----------------

SOVD resource locking for preventing concurrent modification of entity state.
See :doc:`locking` for the full API reference.

Faults Endpoints
----------------

Query and manage faults.

.. note::

   Faults are reported by ROS 2 nodes via the FaultReporter library, not via REST API.
   The gateway queries faults from the ros2_medkit_fault_manager node.

.. note::

   **Per-entity fault scope (``/{entity-path}/faults`` routes).** A fault record
   is the pair (``fault_code``, owner). For a code the fault manager keeps
   ``per_source`` (see ``fault_thresholds.yaml``), the owner is the ``source_id``
   the reporter used and the single entry of the record's ``reporting_sources``,
   so two apps reporting one such ``fault_code`` are two records, each with its
   own status, occurrence count and timestamps, and each cleared on its own. Any
   other code has one shared record that every source reports into. A record is
   in scope for an entity when one of its reporting sources equals one of the
   entity's owned sources or is a path child of one (``<owned>/...``). A shared
   record that apps A and B both reported is therefore in the scope of A, of B
   and of every entity above either, and it is still one record:
   ``DELETE /apps/A/faults/{fault_code}`` clears it for B too, and is refused
   while another client locks B's faults. The owned sources are:

   - an app: its node FQN, or its own id when the app is external
   - a component: the owned sources of its hosted apps, plus its own id when the
     component is external
   - an area: the owned sources of every component in the area and in its
     subareas
   - a function: the owned sources of its host apps and host components

   The same rule, applied to the record whatever its status, decides which
   ``/{entity-path}/faults`` triggers see the record's events, which locks a
   clear honours (while another client locks any entity holding the record, the
   per-code ``DELETE`` refuses it and the bulk and global ``DELETE`` skip it, see
   :doc:`locking`), and which recordings an entity lists and serves (with one
   fallback, see List Bulk Data Items).
   ``GET /api/v1/faults/stream`` names one entity per event, the one whose scope
   holds the record's first reporting source. The last path segment of an owner
   is never read as an entity id.

   An entity shows each ``fault_code`` once per gateway. The entry of a code
   covers every record of it in the entity's scope: on an app, the record of its own source
   and the records of its sub-sources (``<owned>/<suffix>``); on a component, an
   area or a function, every record of the code under it. An entry of one record
   is that record. An entry of several records is their merge:

   - ``status``: the most advanced, ``CONFIRMED`` > ``PREFAILED`` > ``PREPASSED``
     > ``HEALED`` > ``CLEARED``
   - ``severity``: the highest
   - ``occurrence_count``: the sum
   - ``first_occurred``: the earliest; ``last_occurred`` and ``last_passed``: the
     latest
   - ``reporting_sources``: the union
   - ``description`` and the detail's environment data: from the ``CONFIRMED``
     record that occurred last, else from the record that occurred last

   An entity that two aggregated gateways both hold lists the records of each
   gateway separately: the peer's entries are appended after this gateway's
   merge, so one code can show once per gateway. The per-code ``GET``, the
   per-code ``DELETE`` and the bulk ``DELETE`` read only this gateway's fault
   manager: a ``DELETE`` clears this gateway's records and leaves the peer's
   records as they are.

   ``x-medkit.records`` on a list item and on a detail names each record the
   entry covers: ``app_id`` and ``source_id`` (the owner) for a ``per_source``
   record, ``reporting_sources`` for a shared one, and its ``status``. A fault
   item carries vendor fields only inside ``x-medkit``, so it has no top-level
   ``source_id``. The detail of one ``per_source`` record also names its owner as
   ``x-medkit.owner``. A shared record names no owner anywhere: alone in an
   entry, its item and its detail look as they did before records had owners.

   A ``per_source`` ``SENSOR_TIMEOUT`` reported by both the lidar app and the
   temperature sensor app therefore appears on each app's own ``/faults`` page as
   that app's record, and on the component hosting both as one entry with two
   ``x-medkit.records``.

   ``GET /{entity-path}/faults/{fault_code}`` serves the entry of the code over
   every record of it in scope, whatever its status and muted or not, and
   ``DELETE /{entity-path}/faults/{fault_code}`` clears each of those records
   with its own owner. ``DELETE /{entity-path}/faults`` clears each record the
   entity's fault list shows, with its own owner. Like that list, it leaves muted
   records alone; the per-code ``DELETE`` clears a muted record. When the fault
   manager refuses to clear a record, the bulk route answers ``500`` with the
   codes it could not clear in ``parameters.failed_codes``, and so does the
   per-code route when the code covers several records. The records it could
   clear stay cleared.

   A fault LIST's ``x-medkit.source_id`` is something else: the addressed
   entity's own namespace path, which is empty for an external app. Never read it
   as an owner.

``GET /api/v1/faults``
   List all faults across the system, one item per record. A ``per_source`` code
   reported by two sources is two items, each with an ``x-medkit.records`` entry
   naming its app and source. A shared record is one item that names no owner.

``GET /api/v1/components/{id}/faults``
   List all faults for an entity.

   Both endpoints accept an optional ``?status=`` query parameter:

   +-----------------+--------------------------------------------------+
   | Value           | Returns                                          |
   +=================+==================================================+
   | *(default)*     | ``PREFAILED`` + ``CONFIRMED`` (active faults)    |
   +-----------------+--------------------------------------------------+
   | ``pending``     | ``PREFAILED`` only                               |
   +-----------------+--------------------------------------------------+
   | ``confirmed``   | ``CONFIRMED`` only                               |
   +-----------------+--------------------------------------------------+
   | ``cleared``     | ``CLEARED`` + ``HEALED`` + ``PREPASSED``         |
   |                 | (SOVD "cleared" semantics)                       |
   +-----------------+--------------------------------------------------+
   | ``healed``      | ``HEALED`` + ``PREPASSED`` only                  |
   +-----------------+--------------------------------------------------+
   | ``all``         | All statuses                                     |
   +-----------------+--------------------------------------------------+

   **Example Response:**

   .. code-block:: json

      {
        "items": [
          {
            "fault_code": "LIDAR_RANGE_INVALID",
            "severity": "ERROR",
            "message": "Invalid range configuration: min_range > max_range",
            "timestamp": "2025-01-15T10:30:00Z",
            "source": "lidar_driver"
          }
        ],
        "x-medkit": {
          "entity_id": "lidar_sensor",
          "total_count": 1
        }
      }

``GET /api/v1/components/{id}/faults/{fault_code}``
   Get details of a specific fault including environment data.

   **Example Response (200 OK):**

   .. code-block:: json

      {
        "item": {
          "code": "MOTOR_OVERHEAT",
          "fault_name": "Motor temperature exceeded threshold",
          "severity": 2,
          "status": {
            "aggregatedStatus": "active",
            "testFailed": "1",
            "confirmedDTC": "1",
            "pendingDTC": "0"
          }
        },
        "environment_data": {
          "extended_data_records": {
            "first_occurrence": "2026-02-04T10:30:00.000Z",
            "last_occurrence": "2026-02-04T10:35:00.000Z"
          },
          "snapshots": [
            {
              "type": "freeze_frame",
              "name": "motor_temperature",
              "data": 105.5,
              "x-medkit": {
                "topic": "/motor/temperature",
                "message_type": "sensor_msgs/msg/Temperature",
                "full_data": {"temperature": 105.5, "variance": 0.1},
                "captured_at": "2026-02-04T10:30:00.123Z"
              }
            },
            {
              "type": "rosbag",
              "name": "fault_recording",
              "bulk_data_uri": "/apps/motor_controller/bulk-data/rosbags/fault_MOTOR_OVERHEAT_1738664999000",
              "size_bytes": 1234567,
              "duration_sec": 6.0,
              "format": "mcap"
            }
          ]
        },
        "x-medkit": {
          "occurrence_count": 3,
          "reporting_sources": ["/powertrain/motor_controller"],
          "owner": "/powertrain/motor_controller",
          "records": [
            {
              "app_id": "motor_controller",
              "source_id": "/powertrain/motor_controller",
              "status": "CONFIRMED"
            }
          ],
          "severity_label": "ERROR"
        }
      }

   **Status Object:**

   The ``status`` object follows SOVD fault status specification:

   - ``aggregatedStatus``: Overall status (``active``, ``passive``, ``cleared``)
   - ``testFailed``: Test failed indicator (``0`` or ``1``)
   - ``confirmedDTC``: Confirmed DTC indicator (``0`` or ``1``)
   - ``pendingDTC``: Pending DTC indicator (``0`` or ``1``)

   **Extended Data Records:**

   The ``environment_data.extended_data_records`` object carries the fault's
   occurrence timestamps, which are ``Fault.msg``'s ``first_occurred`` and
   ``last_occurred`` (see :doc:`messages`). The list route serves the same
   instants as ``first_occurred`` and ``last_occurred`` in epoch seconds; only
   this detail route renames them and formats them as ISO-8601 UTC with
   millisecond precision:

   - ``first_occurrence``: when the current occurrence started, reset when a
     FAILED event reactivates a CLEARED fault, so it moves with
     ``occurrence_count`` instead of marking the fault's first report ever.
   - ``last_occurrence``: when this fault last occurred, from FAILED events
     only. A PASSED event is the fault ending, not occurring, and does not
     touch this field.

   **Snapshot Types:**

   - ``freeze_frame``: Data captured at fault confirmation. Entity frames for
     faults that were already confirmed when the gateway started are captured
     at gateway start instead and carry ``"capture_origin": "startup"`` in
     their ``x-medkit`` block, unless a frame of the same occurrence was
     reloaded from the freeze-frame store (see
     ``entity_freeze_frame.storage.path`` in the server configuration). That
     frame is served as it was captured. A reloaded frame is held back until
     the fault manager has answered the gateway's startup fault list. While it
     has not, the gateway retries the list, and the fault detail serves no
     ``freeze_frame`` for those faults. This can last from about 10 s to as
     long as the fault manager is down. Then the frame appears with its
     original ``captured_at``, older than the restart. An entity frame also
     carries ``source`` in
     ``x-medkit``, naming the path that read the values
     (``plugin_data_provider`` for the owning plugin's DataProvider,
     ``plugin_x_plc_data_route`` for its ``x-plc-data`` route). These values
     are not a ROS message, so ``topic`` and ``message_type`` are empty and
     ``source`` is the only field saying where the numbers came from. An entity
     frame's ``name`` is the entity whose values it holds. When a component that
     reports a fault yields no values of its own, as the OPC UA plugin's
     component does, the frames are named after the apps it hosts, one per
     hosted app that has values. A component whose plugin serves its own
     values gets its own frame and is not descended into.
     For a plugin-backed entity that reports its link down, the values are the
     plugin's last known ones and may predate the confirmation by the length of
     the outage. Such entries carry ``connected`` (the payload's link flag,
     ``false`` for the loss-of-comms case) and ``source_timestamp`` (the
     payload's own timestamp, verbatim) in ``x-medkit``, both only when the
     plugin's payload reports them. ``captured_at`` always dates the capture,
     not the values.
   - ``rosbag``: Recording file available via bulk-data endpoint

   **Response codes:**

   - **200:** Fault details
   - **400:** ``fault_code`` empty or longer than 256 characters
   - **404:** Fault not found, reported by an app outside this entity's scope,
     or declined by the fault manager
   - **503:** Fault manager unavailable

``DELETE /api/v1/components/{id}/faults/{fault_code}``
   Clear a fault.

   - **200:** Fault cleared by the plugin that serves this entity's faults, with
     the plugin's acknowledgement as the body
   - **204:** Fault cleared
   - **400:** ``fault_code`` empty or longer than 256 characters
   - **404:** Fault not found, reported by an app outside this entity's scope,
     or declined by the fault manager
   - **409:** The entity, or another entity holding one of the code's records,
     is locked by another client. ``parameters.entity_id`` names the locked
     entity, and no record is cleared. With ``auth.hide_inaccessible`` on, a
     locked entity the role does not see is not named (:ref:`role-view`)
   - **500:** The code covers several records and the fault manager refused to
     clear at least one; ``parameters.failed_codes`` names the code
   - **503:** Fault manager unavailable. On an entity whose faults a plugin
     serves, the gateway first reads the fault manager to learn which records
     the code names. When that read times out, the answer is ``503`` and
     nothing is cleared: the fault manager runs and may hold records locked
     through another entity. Only when there is no fault manager on the graph
     is the code taken as the plugin's own: the plugin gets the clear with an
     empty owner, and the answer is the plugin's.

.. note::

   ``503`` on these two routes means the fault manager did not answer - it is
   absent, still starting, or timed out. A fault manager that answers and
   declines the request is reported as ``404``, not ``503``: it is reachable
   and healthy, and the request is what it would not serve. That covers a
   ``fault_code`` it does not hold and one it will not accept - it restricts
   codes to alphanumerics, underscore, hyphen and dot, a narrower set than the
   ``maxLength`` the OpenAPI document publishes, so a short code containing
   anything else is admitted by the gateway and answered ``404``.

   Both nodes bound ``fault_code`` at the published 256 characters, so every
   length the document admits reaches the fault manager.

``DELETE /api/v1/components/{id}/faults``
   Clear all faults for an entity.

   Accepts the optional ``?status=`` query parameter (same values as ``GET /faults``).
   Without it, clears pending and confirmed faults. Muted records are not cleared,
   because the entity's fault list does not show them. Clear one with its per-code
   ``DELETE``. A record that another entity holding it has locked for another
   client is skipped, as the global ``DELETE /api/v1/faults`` skips it.

   On an entity whose faults a plugin serves, the filter applies to the
   fault manager's records and to the plugin's listed items alike, by their
   ``status``. A plugin item whose status is none of the fault manager's is
   cleared only without ``?status=`` or with ``?status=all``.

   - **204:** Faults cleared (or none to clear)
   - **400:** Invalid status parameter
   - **500:** The fault manager refused to clear at least one record;
     ``parameters.failed_codes`` names their codes
   - **503:** Fault manager unavailable. On a plugin entity, also when the
     fault manager is on the graph but its read of the held records timed out

``DELETE /api/v1/faults``
   Clear all faults across the system *(ros2_medkit extension, not SOVD)*.

   Accepts the optional ``?status=`` query parameter (same values as ``GET /faults``).
   Without it, clears pending and confirmed faults.

   - **204:** Faults cleared (or none to clear)
   - **400:** Invalid status parameter
   - **503:** Fault manager unavailable

Logs Endpoints
--------------

Query and configure the /rosout ring buffer for an entity. Supported entity types:
**areas** (aggregated from hosted apps, merged with a namespace prefix query), **components**
(aggregated from hosted apps, merged with a namespace prefix query), **apps** (exact FQN match;
external apps by bare entity id), and **functions** (aggregated from hosted apps).

.. note::

   By default, log entries are sourced from the ``/rosout`` ROS 2 topic. ros2_medkit retains
   the 200 most recent entries per node in an in-memory ring buffer (configurable via
   ``logs.buffer_size`` in ``gateway_params.yaml``). A ``LogProvider`` plugin can replace the
   storage backend or take full ownership of the log pipeline (see plugin development docs).

``GET /api/v1/components/{id}/logs``
   Query log entries aggregated from the component's hosted apps. Child apps resolve via
   the entity cache using the same rule as fault scoping: an external app (plugin-provided,
   no ROS binding) is queried by its bare entity id, every other app by its exact FQN, and
   an external component also returns entries stored under its own id. When the component
   declares a non-empty namespace, a namespace prefix query runs in addition and the results
   are merged and deduplicated, so ROS nodes under the namespace keep contributing even when
   the component also hosts external apps. The response always carries
   ``x-medkit.aggregation_level=component`` and ``aggregated=true``; the ``app_count`` and
   ``aggregation_sources`` fields are populated only when at least one hosted source
   resolves.

``GET /api/v1/apps/{id}/logs``
   Query log entries for the specific app. A ROS-bound app is queried by its exact FQN; an
   external app by its bare entity id (the id ``add_log_entry`` and fault reporting use).

**Query parameters:**

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - Parameter
     - Description
   * - ``severity``
     - Minimum severity filter (``debug`` | ``info`` | ``warning`` | ``error`` | ``fatal``).
       The stricter of this parameter and the entity's configured ``severity_filter`` is applied.
       Without this parameter, the entity's configured ``severity_filter`` (default: ``debug``)
       determines the minimum level. Empty or absent = use entity config only.
   * - ``context``
     - Substring filter applied to the log entry's logger name (``context.node`` in the response).
       Maximum length: 256 characters. Empty or absent = no filter.

**Response 200:**

.. code-block:: json

   {
     "items": [
       {
         "id": "log_42",
         "timestamp": "2026-01-15T10:30:00.123456789Z",
         "severity": "warning",
         "message": "Calibration drift detected",
         "context": {
           "node": "powertrain/engine/temp_sensor",
           "function": "read_sensor",
           "file": "temp_sensor.cpp",
           "line": 99
         }
       }
     ]
   }

The ``context.function``, ``context.file``, and ``context.line`` fields are omitted when empty/zero.

**Severity values** map directly to the ROS 2 log levels:

.. list-table::
   :header-rows: 1
   :widths: 15 15 70

   * - Value
     - ROS 2 level
     - Meaning
   * - ``debug``
     - DEBUG (10)
     - Fine-grained diagnostic information
   * - ``info``
     - INFO (20)
     - Normal operational messages
   * - ``warning``
     - WARN (30)
     - Non-fatal anomalies
   * - ``error``
     - ERROR (40)
     - Errors that may require attention
   * - ``fatal``
     - FATAL (50)
     - Critical failures

``GET /api/v1/components/{id}/logs/configuration`` / ``GET /api/v1/apps/{id}/logs/configuration``
   Return the current log configuration for the entity.

   **Response 200:**

   .. code-block:: json

      {
        "severity_filter": "debug",
        "max_entries": 100
      }

``PUT /api/v1/components/{id}/logs/configuration`` / ``PUT /api/v1/apps/{id}/logs/configuration``
   Update the log configuration for the entity. All body fields are optional.

   **Request body:**

   .. code-block:: json

      {
        "severity_filter": "warning",
        "max_entries": 500
      }

   ``severity_filter`` - minimum severity to return in query results (``debug`` | ``info`` | ``warning`` |
   ``error`` | ``fatal``). Entries below this level are excluded from queries. Default: ``debug``.

   ``max_entries`` - maximum number of entries returned per query. Must be between 1 and 10,000
   (inclusive). Default: ``100``.

   **Response 204:** No content.

   - **400:** Invalid ``severity_filter`` or ``max_entries`` value

Bulk Data Endpoints
-------------------

Access, upload, and delete large binary data (rosbags, calibration files, firmware, etc.)
associated with entities. Read endpoints (GET) support all entity types. Write endpoints
(POST, DELETE) are supported for components and apps only.

List Categories
~~~~~~~~~~~~~~~

``GET /api/v1/{entity-path}/bulk-data``

List available bulk-data categories for an entity. Returns the union of rosbag categories
(from the fault manager) and configured categories (from ``bulk_data.categories``).

**Supported entity paths:**

- ``/apps/{app-id}``
- ``/components/{component-id}``
- ``/areas/{area-id}``
- ``/functions/{function-id}``
- ``/areas/{area-id}/subareas/{subarea-id}``
- ``/components/{component-id}/subcomponents/{subcomponent-id}``

**Example:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/motor_controller/bulk-data

**Response (200 OK):**

.. code-block:: json

   {
     "items": ["rosbags", "calibration", "firmware"]
   }

List Bulk Data Items
~~~~~~~~~~~~~~~~~~~~

``GET /api/v1/{entity-path}/bulk-data/{category}``

List all bulk-data items in a category for the entity.

**Example:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags

**Response (200 OK):**

.. code-block:: json

   {
     "items": [
       {
         "id": "fault_MOTOR_OVERHEAT_1738664999000",
         "name": "fault_MOTOR_OVERHEAT_1738664999000 recording 2026-02-04T10:30:00.000Z",
         "mimetype": "application/x-mcap",
         "size": 1234567,
         "creation_date": "2026-02-04T10:30:00.000Z",
         "x-medkit": {
           "fault_codes": ["MOTOR_OVERHEAT", "MOTOR_STALL"],
           "duration_sec": 6.0,
           "format": "mcap",
           "priority": 900,
           "deletable": false,
           "recording_id": "fault_MOTOR_OVERHEAT_1738664999000",
           "storage_files": 1
         }
       }
     ]
   }

For ``rosbags``, the descriptor ``id`` is the recording id - the bag directory
name - and it is what the download URL takes. There is **one descriptor per
recording**, not one per fault: faults confirmed in one burst share a single
recording, and ``x-medkit.fault_codes`` lists the code of every record of the
entity attached to it. A recording therefore reports its size once. One fault
code can appear on several descriptors, one per occurrence it kept, told apart
by ``creation_date``, which is the time that recording was made.

An entity lists a recording when a record it was captured for is in the
entity's fault scope (see Faults Endpoints), whatever the record's status and
including a muted record. An entity whose scope resolves no reporting source at
all, for example a manifest component that hosts no app, matches reporting
sources against its own node FQN, or its namespace when it has no FQN, instead.
A function that hosts nothing lists no recording. The listing reads the fault
list first, then the recordings of each source the entity owns. When either
read fails, it answers ``503`` rather than an empty or partial list. The
fault manager's own App lists every recording: its source is the fault
manager's FQN, ``/fault_manager``, or ``<fault_manager.namespace>/fault_manager``.
A Component or Function whose sources include that FQN, such as the host
Component of runtime discovery, lists every recording too. A recording that is
stored but whose directory cannot be looked up now is not an item: it is named
in ``x-medkit.errors``.

``x-medkit.priority`` is the recording's retention priority: the highest
``priority`` of every fault attached to the recording, also the faults this
entity's list leaves out, from each fault's current severity (see Rosbag
Retention Rules in :doc:`/config/fault-manager`). It is ``0`` when the fault
manager runs without a valid retention configuration. A client that fetches the
most important recordings first sorts by ``priority``, then by
``creation_date``.

``x-medkit.deletable`` is ``true`` when every fault linked to the recording,
also the faults this entity's list leaves out, is CLEARED or HEALED at the time
of the listing: the status the :ref:`rosbag delete <rest-rosbag-delete>` needs.
It says nothing else: a delete can still answer ``503`` when the fault manager's
store or audit log cannot answer.

**Which entity downloads a recording.** The download route and the
:ref:`manifest and file routes <rest-rosbag-recording-files>` serve a recording
to an entity whose sources include the fault manager's FQN, or when one of the
records the recording is attached to is in the entity's fault scope, the rule
of the list above. A fault-code URL serves the newest recording among the
entity's records of that code.


``x-medkit.storage_files`` is how many storage files the recording is held in,
read from the recording's own metadata. A ``1`` is the normal case and says the
download below hands over the whole recording. A larger number is a split
recording, and then the download hands over the first of those files. The field
is omitted when the gateway cannot read the recording's metadata or the metadata
names no file. An absent field means the count is not known here.

For a recording that meets the rule below, ``size`` is the number of bytes the
download route puts on the wire, so a client can size a buffer or a progress bar
from the listing. For a rosbag held in a single storage file, which is the normal case,
that is the file (``.mcap`` or ``.db3``) and it is the only file the
download serves. The bag directory also holds ``metadata.yaml``, and those bytes
are not part of the transfer.

.. _rest-recording-size-rule:

**One recording, one size.** The descriptor ``size`` here, the
``environment_data.snapshots[].size_bytes`` a fault reports for the same
recording, and the ``Content-Length`` of its download are the same number when
the bag's ``metadata.yaml`` names exactly one storage file, that name is a direct
child of the bag directory ending in ``.db3`` or ``.mcap``, and the file is
present as a regular file, not a symbolic link - the normal case - and that
number is the storage file. A recording also has a footprint on disk, its stored
total, which is larger because the directory holds ``metadata.yaml`` and
``manifest.json`` as well. That figure is what the recording spends against its
storage quota and is not reported for such a recording.

**A split recording.** Past the configured maximum bag size, ``metadata.yaml``
names several storage files. The descriptor ``size`` and the nested
``size_bytes`` are then the sum of those files, which is the ``total_bytes`` of
the recording's manifest and what a client receives when it fetches every file
through :ref:`the manifest and file routes <rest-rosbag-recording-files>`. The
download route below hands over the first of those files, so ``size`` exceeds
its ``Content-Length``.

Three shapes fall outside these rules, and there the numbers part deliberately:

- a bag with no ``metadata.yaml``, one that is a symbolic link, one that cannot
  be parsed, or one that names no storage file;
- a bag where a named storage file is absent from the directory;
- a name that points outside the bag directory, at anything other than a
  regular file (a symbolic link, a directory), or at a file that is neither
  ``.db3`` nor ``.mcap``. The gateway and the fault manager both decline such a
  name, because a name decides which file on the host is served and measured.
  The download never serves a storage file that is a symbolic link either.

In each of them the descriptor ``size`` and the nested ``size_bytes`` carry the
recording's stored total. Which file the download hands over depends on whether
the metadata names any files:

- **The metadata names files.** The download serves the first file named in
  ``relative_file_paths`` and no other. For a split recording that is the first
  segment, where the recording starts, so ``size`` exceeds ``Content-Length``,
  and ``x-medkit.storage_files`` says how many segments the recording has. When
  that first file is absent, or is a name the gateway declines, the download
  answers ``500``. It does not fall back to a later segment or to another
  storage file in the bag directory, because neither is the start of the
  recording the descriptor describes. Which file is served does not depend on
  directory order.
- **The metadata names no file, or cannot be read.** The download serves the
  first regular ``.db3`` or ``.mcap`` the bag directory yields, ``size`` can
  exceed ``Content-Length``, and ``x-medkit.storage_files`` is omitted. When the
  directory holds no regular storage file, the download answers ``500``.

The download never serves a storage file that is a symbolic link. A split
recording with a manifest is fetched file by file through
:ref:`the manifest and file routes <rest-rosbag-recording-files>`. Without a
manifest, its storage files after the first are not addressable over the API.

Download Bulk Data
~~~~~~~~~~~~~~~~~~

``GET /api/v1/{entity-path}/bulk-data/{category}/{id}``

Download a specific bulk-data file.

**Response Headers:**

- ``Content-Type``: the media type of the stored artifact - see below
- ``Content-Disposition``: ``attachment; filename="<name>"``. For a rosbag the
  name is ``<recording_id>.<format>``: the recording actually served, which for
  a pre-#620 fault-code URL is not the segment the client sent, and the format
  is the one persisted at capture time (``mcap`` or ``sqlite3``). For every
  other category it is the stored item's own name, e.g. ``report.zip``.
- ``Content-Length``: the served file's length. For a rosbag that is the
  recording's single storage file, or, when the recording is split, the first
  of its storage files. For how it relates to the descriptor ``size`` and
  ``x-medkit.storage_files`` of the same recording, see
  :ref:`One recording, one size <rest-recording-size-rule>`
- ``Accept-Ranges``: ``bytes`` - the download is served by a range-aware
  provider, so a client may fetch part of the file
- ``Access-Control-Expose-Headers``: ``Content-Disposition``

**Media types.** The OpenAPI document declares
``application/x-mcap``, ``application/x-sqlite3`` and
``application/octet-stream`` for this response, followed by ``*/*``. That is
not hedging: for the ``rosbags`` category the type is derived from the
recorded storage format and is one of the three named types, but every other
category serves back the media type recorded when the file was uploaded, which
is chosen by the uploading client. Uploading a ``text/csv`` makes the download
serve ``text/csv``. The named types are declared because they *are*
derivable; ``*/*`` is declared because the rest genuinely is not.

There is no response schema, for either status. The body is raw file content,
and OpenAPI 3.1 has no way to say "bytes" - ``format: binary`` was an OpenAPI
3.0 idiom that 3.1 dropped when it aligned with JSON Schema 2020-12. A
schema-free media type entry is the accurate description.

**Which recordings an entity serves.** A recording belongs to the fault records
it is attached to, each a (``fault_code``, owner) pair, and a burst attaches
several. An entity serves a recording when one of those records is in the
entity's fault scope, the scope its fault list uses, so every recording an
entity lists downloads through it, here and on the manifest and file routes. The
recording of a shared record follows the record to every app that reported it.
A fault code the entity also owns a record of is not enough: two apps reporting
one ``per_source`` code each download their own recording and get ``404`` on
the other's, whether or not either record has been cleared, while the component
hosting both serves both.

A ``rosbags`` URL whose last segment is a fault code rather than a recording id,
the form that predates recording ids, serves the newest recording among this
entity's records of that code: the newest of the recordings its listing shows
for the code. ``404`` when the listing shows none.

**Range requests.** A request carrying a ``Range`` header is answered with
**206 Partial Content** and a ``Content-Range: bytes <first>-<last>/<total>``
header instead of ``200``; the body is the requested slice. Several ranges in
one request are answered as a single ``multipart/byteranges`` body, which is
declared on the 206 only - the 200 can never carry it.

Ranges follow RFC 9110 section 14.1.2. ``Content-Range`` always carries
absolute first and last bytes: ``bytes=1000-`` on a file of 8076737 bytes is
answered with ``bytes 1000-8076736/8076737``, and ``bytes=-500`` with
``bytes 8076237-8076736/8076737``. A last byte at or past the end means "to
the end", so a client asking for fixed chunks gets the shorter last chunk as a
``206``. A range whose first byte is at or past the end is left out of the
answer. Only when no range is left is the request answered with ``416``, with
``Content-Range: bytes */<total>`` and ``parameters.size`` set to the file size.

An error answer is never cut by the ``Range``: a ``401`` or a ``404`` to a
ranged request carries the whole error document.

**Example:**

.. code-block:: bash

   curl -O -J http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags/fault_MOTOR_OVERHEAT_1738664999000

   # One byte range
   curl -H 'Range: bytes=0-1023' \
     http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags/550e8400-e29b-41d4-a716-446655440000

**Response Codes:**

- **200 OK**: File content
- **206 Partial Content**: The byte range requested via ``Range``, with ``Content-Range``
- **404 Not Found**: Entity, category, or bulk-data ID not found, or a
  recording none of this entity's records is attached to
- **416 Range Not Satisfiable**: No range of the ``Range`` header starts inside
  the file, with ``Content-Range: bytes */<total>``. Also sent when the header
  could not be parsed, which is not specific to this endpoint - see
  :ref:`rest-range-rejection`.
- **503 Service Unavailable**: ``rosbags`` only. The fault manager did not
  answer a call the download needs: the record list, the recording lookup, or,
  for a URL that names a fault code, the rosbag list of a source the entity
  owns. A ``404`` would say the recording does not exist.

Upload Bulk Data
~~~~~~~~~~~~~~~~

``POST /api/v1/{entity-path}/bulk-data/{category}``

Upload a new bulk-data file to the specified category. Files are sent as
``multipart/form-data``. The ``rosbags`` category does not accept uploads: its
recordings are made by the fault manager.

**Supported entity types:** components, apps only. Areas and functions return 405.

**Form Fields:**

.. list-table::
   :header-rows: 1
   :widths: 20 15 65

   * - Field
     - Required
     - Description
   * - ``file``
     - Yes
     - The file to upload (binary data with filename and content type).
   * - ``description``
     - No
     - Human-readable description of the file.
   * - ``metadata``
     - No
     - JSON string with arbitrary key-value metadata.

**Example:**

.. code-block:: bash

   curl -X POST http://localhost:8080/api/v1/components/motor_controller/bulk-data/calibration \
     -F "file=@calibration_data.bin;type=application/octet-stream" \
     -F "description=Motor calibration parameters v2.1" \
     -F 'metadata={"version": "2.1", "author": "engineer_01"}'

**Response (201 Created):**

.. code-block:: json

   {
     "id": "calibration_1739612345000000000_ab12cd34",
     "name": "calibration_data.bin",
     "mimetype": "application/octet-stream",
     "size": 4096,
     "creation_date": "2026-03-15T14:30:00.000Z",
     "description": "Motor calibration parameters v2.1",
     "x-medkit": {
       "version": "2.1",
       "author": "engineer_01"
     }
   }

**Response Headers:**

- ``Location``: ``/api/v1/components/motor_controller/bulk-data/calibration/calibration_1739612345000000000_ab12cd34``

**Error Responses:**

- **400 Bad Request**: Missing ``file`` field, unknown category, or ``rosbags`` category
- **405 Method Not Allowed**: Upload attempted on areas or functions
- **413 Payload Too Large**: File exceeds ``bulk_data.max_upload_size``

Delete Bulk Data
~~~~~~~~~~~~~~~~

``DELETE /api/v1/{entity-path}/bulk-data/{category}/{id}``

Delete a specific bulk-data item. In the ``rosbags`` category it deletes one
recording, see :ref:`rest-rosbag-delete`.

**Supported entity types:** components, apps only. Areas and functions return 405.

**Example:**

.. code-block:: bash

   curl -X DELETE http://localhost:8080/api/v1/components/motor_controller/bulk-data/calibration/calibration_1739612345000000000_ab12cd34

**Response Codes:**

- **204 No Content**: Item deleted successfully
- **404 Not Found**: Entity, category, or bulk-data ID not found
- **405 Method Not Allowed**: Delete attempted on areas or functions
- **409 Conflict**: Another client holds the entity's ``bulk-data`` lock
  (``lock-broken``), or a fault linked to a rosbag recording is neither CLEARED
  nor HEALED
- **503 Service Unavailable**: The fault manager did not answer a rosbag delete

.. _rest-rosbag-delete:

Delete a Rosbag Recording
~~~~~~~~~~~~~~~~~~~~~~~~~

``DELETE /api/v1/{apps|components}/{id}/bulk-data/rosbags/{recording_id}``

Deletes one recording: every storage file of it (a split recording goes whole),
its directory, and every row that links a fault to it, also the faults of other
entities. A client that keeps copies downloads them first, then deletes the
recording once its faults are CLEARED or HEALED. The delete does not depend on
the retention configuration. It needs the OPERATOR role, and a lock another
client holds on the entity's ``bulk-data`` refuses it with ``409``
``lock-broken``.

.. code-block:: bash

   curl -X DELETE http://localhost:8080/api/v1/apps/motor_controller/bulk-data/rosbags/fault_MOTOR_OVERHEAT_1738664999000

- **204 No Content**: every fault linked to the recording is CLEARED or HEALED.
  The rows are gone, so the recording is no longer listed or downloadable, and
  the fault manager removes the directory right after, on its retention worker,
  as for every other removal. A directory that cannot be removed is logged by
  the fault manager.
- **404 Not Found**: the id is not a recording, or the recording is outside
  the entity's scope (the rule of the download route), or it was deleted
  already. Only an id the fault manager holds no recording for carries
  ``vendor_code`` ``x-medkit-recording-not-found``. A fault code is not a
  recording id here.
- **409 Conflict** with ``error_code`` ``precondition-not-fulfilled``: a linked
  fault is neither CLEARED nor HEALED: PREFAILED, PREPASSED, CONFIRMED or any
  other stored status. ``parameters.fault_codes`` names those faults. Nothing is
  deleted. Clear them, or wait until they heal.
- **503 Service Unavailable**: the fault manager, its store or its audit log
  could not answer, or the outcome of removing the rows is unknown (a
  PostgreSQL connection lost at the commit). The directory then stays. The
  same answer, with nothing deleted, for a recording the fault manager holds
  but whose directory it cannot look up now (a permission or I/O error), or
  does not find while its storage path is unavailable (see
  ``ROSBAG_STORAGE_UNAVAILABLE`` in :doc:`/config/fault-manager`): the listing
  names it in ``x-medkit.errors``. Once a listing or a download finds the
  directory again (on an unavailable storage path: the store marker of the
  saved store id, or for a store from before the marker a recorded directory),
  the delete answers as described here. A
  ``503`` after the gateway's call to the fault manager timed out
  (``fault_manager.service_timeout_sec``) leaves the outcome unknown: the fault
  manager can still finish the delete. List the recordings again to see whether
  the recording is gone.

With the audit log on, the fault manager writes one ``rosbag_deleted`` event per
linked fault before it removes the rows, in every audit mode. The event records
the decision: when the removal then fails (``503``), the event stays and so does
the recording (after a commit of unknown outcome, at least its directory), and a
later delete writes a new event. With
``audit_log.fail_closed: true`` an event that cannot be written stops the
delete: ``503``, nothing deleted.

.. _rest-rosbag-recording-files:

Rosbag Recording Manifest and Files
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

A recording past ``snapshots.rosbag.max_bag_size_mb`` is several storage files,
and the download route above serves the first of them. These two routes let a
client fetch a whole recording and check what it received.

``GET /api/v1/{entity-path}/bulk-data/rosbags/{recording_id}/manifest``

``GET /api/v1/{entity-path}/bulk-data/rosbags/{recording_id}/files/{index}``

``{recording_id}`` is a recording id, the descriptor ``id`` of the listing. A
fault code is not accepted here. Authorization is the same as for the download
route.

**The manifest.** The fault manager writes ``manifest.json`` into the recording
directory when it closes the recording. The manifest route returns that file
byte for byte as ``application/json``. A ``Range`` header is ignored on this
route: the answer is always the whole file.

.. code-block:: json

   {
     "manifest_version": 1,
     "recording_id": "fault_LIDAR_DEGRADED_1794246561043",
     "format": "mcap",
     "created_at_ns": 1794246561043000000,
     "total_bytes": 106611114,
     "files": [
       {
         "name": "fault_LIDAR_DEGRADED_1794246561043_0.mcap",
         "size": 53006926,
         "sha256": "5214ac92d2edc3f9e5fee273b5cfb0c82dae555680973a416502b1f67adb1952"
       },
       {
         "name": "fault_LIDAR_DEGRADED_1794246561043_1.mcap",
         "size": 53604188,
         "sha256": "42c8ef7be611792db3347d7722017a1081e5ea53c93d4c72a73fe15057ba9046"
       }
     ]
   }

- ``files`` is in recording order, the order ``metadata.yaml`` names the files
  in. Do not sort by name: ``_10`` sorts before ``_2``.
- ``total_bytes`` is the sum of the file sizes. ``metadata.yaml`` is not listed
  and not counted.
- ``format`` is ``mcap`` or ``sqlite3`` and holds for every file.
- Every file has a ``sha256``, computed once when the recording is closed.
- The manifest is never rewritten. If a later read of the same id returns
  different bytes, the id names a different recording now.
- There are no message counts and no time ranges. Read those from the files.
- A symbolic link is never part of a recording. A recording whose storage file
  is a link gets no manifest, and the routes do not follow a link.

A recording written before this feature has no manifest, and so does one whose
manifest could not be written. The listing tells them apart: a descriptor
carries ``"manifest": true`` in ``x-medkit`` when the recording has a manifest,
and has no ``manifest`` key otherwise.

**One file.** The file route returns ``files[index]`` as
``application/octet-stream`` with ``Accept-Ranges: bytes``. ``{index}`` is a
decimal position in the manifest's ``files``. A file name is not accepted.

.. code-block:: bash

   BASE=http://localhost:8080/api/v1/apps/lidar/bulk-data/rosbags/fault_LIDAR_DEGRADED_1794246561043

   curl -s $BASE/manifest -o manifest.json
   curl -s $BASE/files/0 -o part_0.mcap

   # Resume file 0 from byte 1000
   curl -s -H 'Range: bytes=1000-' $BASE/files/0

**Range requests** work as on the download route. A ``200`` carries
``Content-Length`` of the whole file. A ``206`` carries ``Content-Length`` of
the returned range and an absolute ``Content-Range`` such as
``bytes 1000-8076736/8076737``. A last byte past the end is read as the end of
the file. A request is answered with ``416`` only when no range starts inside
the file, and that answer carries ``Content-Range: bytes */<size>``.

**Response Codes:**

- **200 OK**: The manifest, or the whole file
- **206 Partial Content**: The requested byte range of the file
- **404 Not Found** with ``vendor_code`` ``x-medkit-recording-not-found``: the
  fault manager answered and holds no recording with this id. This is the only
  answer that says the recording does not exist.
- **404 Not Found** without that vendor code: unknown entity, a recording that
  belongs to another entity, a recording without a manifest, an index past the
  list or not a number, or a file that is missing on disk or is a symbolic
  link. It says nothing about
  whether the recording exists.
- **416 Range Not Satisfiable**: no range starts inside the file.
  ``Content-Range: bytes */<size>`` and ``parameters.size`` carry the file size.
- **503 Service Unavailable**: the fault manager did not answer, or it holds the
  recording but cannot look up its directory now (a permission or I/O error, or
  the rosbag storage is unavailable). Try again later.

**The listing is complete or refused.** ``GET
/api/v1/{entity-path}/bulk-data/rosbags`` answers ``503`` when the fault manager
cannot be read for any of the sources the entity covers, or for every recording
on the fault manager's own App. A ``200`` names every recording of the entity:
``items`` holds the readable ones, and ``x-medkit.errors`` holds one SOVD
``DataError`` for each recording the fault manager stores but whose directory
it cannot look up now (a permission or I/O error, or the rosbag storage is
unavailable). Such a recording is not in ``items``, and its manifest and file
routes answer ``503``. An empty ``items`` with no ``x-medkit.errors`` means
there are no recordings.

.. code-block:: json

   {
     "items": [],
     "x-medkit": {
       "errors": [
         {
           "path": "/items",
           "error": {
             "error_code": "vendor-error",
             "vendor_code": "x-medkit-recording-unavailable",
             "message": "Recording fault_LIDAR_DEGRADED_1794246561043 is stored, but its directory cannot be looked up now",
             "parameters": {"recording_id": "fault_LIDAR_DEGRADED_1794246561043"}
           }
         }
       ]
     }
   }

``path`` points at ``items``, the list the recording is missing from.
``parameters.recording_id`` names the recording; it is the descriptor ``id``
the recording has once its directory can be looked up again.

A recording downloads under an entity, also through the manifest and file
routes, when the entity's sources include the fault manager's node, which lists
and downloads every recording, or when one of its faults has a reporting source
equal to one of the entity's sources, or has every reporting source at or below
the entity's sources at a ``/`` boundary.

Software Updates
----------------

Manage software update packages with an async prepare/execute lifecycle.
The updates feature requires a plugin implementing ``UpdateProvider`` to be loaded
via the plugin framework (see :doc:`/config/server`).
Without such a plugin updates are not supported: every endpoint answers ``404``
``x-medkit-resource-not-supported`` and none is documented (see
:ref:`Resources <config-resources>` in :doc:`/config/server`).

``GET /api/v1/updates``
   List all registered update packages.

   **Query Parameters:**

   - ``origin`` (optional): Filter by origin (``remote`` or ``proximity``)
   - ``target-version`` (optional): Filter by target version

   **Example Response (200 OK):**

   .. code-block:: json

      {
        "items": ["firmware-v2.1", "calibration-update-3"]
      }

``POST /api/v1/updates``
   Register a new update package.

   **Request Body:**

   .. code-block:: json

      {
        "id": "firmware-v2.1",
        "update_name": "Firmware Update v2.1",
        "automated": true,
        "origins": ["remote"],
        "duration": 600,
        "size": 52428800,
        "updated_components": ["ecu_main"],
        "affected_components": ["ecu_main", "ecu_secondary"]
      }

   **Response (201 Created):**

   .. code-block:: json

      {
        "id": "firmware-v2.1"
      }

   **Response Headers:**

   - ``Location``: ``/api/v1/updates/firmware-v2.1``

``GET /api/v1/updates/{id}``
   Get full metadata for a specific update package.

   **Response (200 OK):**

   Returns the JSON metadata as registered.

   - **404 Not Found:** Package does not exist

``DELETE /api/v1/updates/{id}``
   Delete an update package.

   - **204 No Content:** Package deleted
   - **404 Not Found:** Package does not exist
   - **409 Conflict:** Operation in progress for this package

``PUT /api/v1/updates/{id}/prepare``
   Trigger preparation of an update (download, verify, check dependencies).
   Runs asynchronously - poll the status endpoint for progress.

   - **202 Accepted:** Preparation started
   - **404 Not Found:** Package does not exist
   - **409 Conflict:** Operation already in progress

   **Response Headers:**

   - ``Location``: ``/api/v1/updates/{id}/status``

``PUT /api/v1/updates/{id}/execute``
   Trigger execution of a prepared update (install). Only succeeds after
   prepare has completed.

   - **202 Accepted:** Execution started
   - **400 Bad Request:** Package not prepared
   - **404 Not Found:** Package does not exist
   - **409 Conflict:** Operation already in progress

   **Response Headers:**

   - ``Location``: ``/api/v1/updates/{id}/status``

``PUT /api/v1/updates/{id}/automated``
   Trigger automated update (prepare + execute in one step). Only works
   for packages that support automated mode.

   - **202 Accepted:** Automated update started
   - **400 Bad Request:** Package does not support automated mode
   - **404 Not Found:** Package does not exist
   - **409 Conflict:** Operation already in progress

   **Response Headers:**

   - ``Location``: ``/api/v1/updates/{id}/status``

``GET /api/v1/updates/{id}/status``
   Get the current status and progress of an update operation.

   **Example Response (200 OK):**

   .. code-block:: json

      {
        "status": "inProgress",
        "progress": 65,
        "sub_progress": [
          {"name": "download", "progress": 100},
          {"name": "verify", "progress": 30}
        ],
        "x-medkit": {
          "phase": "preparing"
        }
      }

   **Status values:** ``pending``, ``inProgress``, ``completed``, ``failed``

   A successful ``POST /api/v1/updates`` seeds a ``pending`` status for the package,
   so this endpoint returns ``200`` with ``{"status": "pending", "x-medkit": {"phase": "none"}}``
   immediately after registration, before any ``prepare`` or ``execute`` call.

   **Vendor extension ``x-medkit.phase``** (non-standard, SOVD-compatible):
   ``none``, ``preparing``, ``prepared``, ``executing``, ``executed``,
   ``failed``, ``deleting``. Differentiates "prepare completed" (``status``
   ``completed`` + ``x-medkit.phase`` ``prepared``) from "execute completed"
   (``status`` ``completed`` + ``x-medkit.phase`` ``executed``). Clients that
   only consume the standard ``status`` field continue to work unchanged.

   When ``status`` is ``failed``, an ``error`` object is included:

   .. code-block:: json

      {
        "status": "failed",
        "error": {
          "error_code": "internal-error",
          "message": "Download failed: connection timeout"
        }
      }

   - **404 Not Found:** Package is not registered

Cyclic Subscriptions
--------------------

Cyclic subscriptions provide periodic push-based delivery of any SOVD resource collection
via Server-Sent Events (SSE). A client creates a subscription specifying the resource URI
(data, faults, configurations, logs, or ``x-`` vendor extensions) and a delivery interval.
The server then pushes the latest value at the requested frequency.

Subscriptions are temporary - they do not survive server restart.

**Supported collections:**

- ``data`` - Topic data. Requires a resource path naming the topic, e.g. ``/data/temperature``
- ``faults`` - Fault list. Streamed as a whole; no resource path
- ``configurations`` - Parameter values. Streamed as a whole; no resource path
- ``logs`` - Application log entries from ``/rosout``. Streamed as a whole; no resource path
- ``x-*`` - Vendor extensions (e.g. ``x-medkit-graph``). Streamed as a whole; no resource path

A collection that is streamed as a whole delivers every item of that collection on
every tick. A resource URI naming a single item of such a collection is refused with
400 ``x-medkit-invalid-resource-uri`` rather than accepted and answered with the whole
collection.

**Interval values:**

- ``fast`` - 50ms sampling period
- ``normal`` - 200ms sampling period (default)
- ``slow`` - 500ms sampling period

``POST /api/v1/{entity_type}/{entity_id}/cyclic-subscriptions``
   Create a new cyclic subscription.

   Response: **201 Created** with a ``Location`` header pointing to the new
   subscription.

   **Applies to:** ``/apps``, ``/components``, ``/functions``

   **Request Body:**

   .. code-block:: json

      {
        "resource": "/api/v1/apps/temp_sensor/data/temperature",
        "protocol": "sse",
        "interval": "normal",
        "duration": 300
      }

   **Fields:**

   - ``resource`` (string, required): Full SOVD resource URI to observe
     (e.g. ``/api/v1/apps/{id}/data/{topic}``, ``/api/v1/apps/{id}/faults``,
     ``/api/v1/functions/{id}/x-medkit-graph``). The URI ends at the collection
     unless that collection's sampler narrows its payload to a named resource.
     The item path is percent-decoded as a GET path is, so an encoded topic or
     plugin item name addresses the item GET of the same URI reads. A
     member-qualified id (``member:/topic``) is not resolved by a subscription;
     use the bare item id.
   - ``protocol`` (string, optional): Transport protocol. Only ``"sse"`` supported. Default: ``"sse"``
   - ``interval`` (string, required): One of ``fast``, ``normal``, ``slow``
   - ``duration`` (integer, required): Subscription lifetime in seconds.
     Must be > 0 and <= ``sse.max_duration_sec`` (default: 3600)

   **Error responses:**

   - **400** ``invalid-parameter`` - Invalid interval, duration <= 0, or duration exceeds max
   - **400** ``x-medkit-invalid-resource-uri`` - Malformed resource URI, path traversal,
     ``data`` without a topic path, or a resource path on a collection that is streamed
     as a whole
   - **400** ``x-medkit-entity-mismatch`` - Resource URI references different entity than route
   - **400** ``x-medkit-collection-not-supported`` - Entity doesn't support the collection
   - **400** ``x-medkit-collection-not-available`` - No data provider registered for collection
   - **400** ``x-medkit-unsupported-protocol`` - Requested protocol not available
   - **409** ``lock-broken`` - Another client holds a lock that covers the entity's
     ``cyclic-subscriptions`` (see :doc:`locking`)
   - **501** ``not-implemented`` - The gateway does not serve the resource subscribed to
   - **503** ``service-unavailable`` - Max subscription capacity reached

   **Response 201 Created:**

   .. code-block:: json

      {
        "id": "sub_001",
        "observed_resource": "/api/v1/apps/temp_sensor/data/temperature",
        "event_source": "/api/v1/apps/temp_sensor/cyclic-subscriptions/sub_001/events",
        "protocol": "sse",
        "interval": "normal"
      }

``GET /api/v1/{entity_type}/{entity_id}/cyclic-subscriptions``
   List all active cyclic subscriptions for an entity. Returns ``{"items": [...]}``.

``GET /api/v1/{entity_type}/{entity_id}/cyclic-subscriptions/{id}``
   Get details of a single subscription.

``PUT /api/v1/{entity_type}/{entity_id}/cyclic-subscriptions/{id}``
   Update ``interval`` and/or ``duration`` of an existing subscription.
   Only provided fields are updated. Updating ``duration`` resets the
   expiry timer from the current time (not from the original creation time).

   **Request Body:**

   .. code-block:: json

      {
        "interval": "fast",
        "duration": 600
      }

   Another client's lock on ``cyclic-subscriptions`` answers **409**
   ``lock-broken``, as on create.

``DELETE /api/v1/{entity_type}/{entity_id}/cyclic-subscriptions/{id}``
   Cancel and remove a subscription. Returns 204 No Content, or **409**
   ``lock-broken`` while another client's lock covers ``cyclic-subscriptions``.

``GET /api/v1/{entity_type}/{entity_id}/cyclic-subscriptions/{id}/events``
   SSE event stream. Connect to receive periodic data updates.

   **Response Headers:**

   .. code-block:: text

      Content-Type: text/event-stream
      Cache-Control: no-cache
      Connection: keep-alive

   **Event Format (EventEnvelope):**

   .. code-block:: text

      data: {"timestamp":"2026-02-14T10:30:00.250Z","payload":{"id":"/temperature","data":{"data":23.5}}}

   The stream auto-closes when the duration expires, the client disconnects,
   or the subscription is deleted.

**Multi-collection examples:**

Subscribe to faults on a component:

.. code-block:: json

   {
     "resource": "/api/v1/components/ecu1/faults",
     "interval": "slow",
     "duration": 600
   }

Subscribe to a specific configuration parameter:

.. code-block:: json

   {
     "resource": "/api/v1/apps/temp_sensor/configurations/calibration_offset",
     "interval": "normal",
     "duration": 120
   }

Scripts
-------

Upload, manage, and execute diagnostic scripts on entities.
*(ISO 17978-3, 7.15)*

Scripts are available on **Components** and **Apps** entity types.
The feature must be enabled by setting ``scripts.scripts_dir`` in the gateway configuration.

Script Error Statuses
~~~~~~~~~~~~~~~~~~~~~

Beyond the usual 400 / 404 / 500, and 404 ``x-medkit-resource-not-supported``
on every script endpoint when no scripts backend is configured, each endpoint
answers only what its own backend call can produce. With the built-in backend:

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Endpoint
     - Extra statuses
   * - ``POST .../scripts`` (upload)
     - **413** ``script-file-too-large`` - file over the configured size limit
   * - ``DELETE .../scripts/{script_id}``
     - **409** ``script-managed`` (manifest-owned, not editable) or
       ``script-running``
   * - ``POST .../scripts/{script_id}/executions``
     - **429** ``script-concurrency-limit``
   * - ``PUT .../executions/{execution_id}``
     - **409** ``script-not-running``
   * - ``DELETE .../executions/{execution_id}``
     - **409** ``script-running``

The listing and read endpoints (``GET .../scripts``,
``GET .../scripts/{script_id}``, ``GET .../executions/{execution_id}``) add
nothing to the blanket set.

The 429 is the **script manager's** concurrency limit, not the HTTP rate
limiter's: it is answered whether or not ``rate_limiting.enabled`` is set, and
carries no ``Retry-After`` or ``X-RateLimit-*`` headers. See
:ref:`rate-limiting` for the other 429. When the limiter is on, both can answer
429 on the execution-start route and the document can only describe one: the
route's own declaration wins, so that operation's 429 is documented as the
script manager's, without the limiter's headers. The body shape is the same
either way.

``script-already-exists`` is defined for backends that maintain their own
registry (a plugin with a SQLite store, say); the built-in backend generates
ids and never returns it.

Upload Script
~~~~~~~~~~~~~

``POST /api/v1/{entity_type}/{entity_id}/scripts``
   Upload a diagnostic script via ``multipart/form-data``.

   - **file** (required): The script file (Python, bash, or sh)
   - **metadata** (optional): JSON with name, description, parameters_schema

   Response: **201 Created** with ``Location`` header pointing to the new script.

   .. note::

      Uploads can be disabled by setting ``scripts.allow_uploads: false`` in the
      gateway configuration. When disabled, POST returns 400. Pre-deployed
      manifest scripts remain available for execution.

List Scripts
~~~~~~~~~~~~

``GET /api/v1/{entity_type}/{entity_id}/scripts``
   List all scripts for an entity. Returns ``{"items": [...]}``.

Get Script
~~~~~~~~~~

``GET /api/v1/{entity_type}/{entity_id}/scripts/{script_id}``
   Get metadata for a specific script.

Delete Script
~~~~~~~~~~~~~

``DELETE /api/v1/{entity_type}/{entity_id}/scripts/{script_id}``
   Delete an uploaded script. Returns **204 No Content**.
   Returns **409** if the script is manifest-managed or currently executing, or was stopped and its
   process has not exited yet.

Start Execution
~~~~~~~~~~~~~~~

``POST /api/v1/{entity_type}/{entity_id}/scripts/{script_id}/executions``
   Start a new execution of a script.

   **Request Body:**

   .. code-block:: json

      {
        "execution_type": "now",
        "parameters": {"threshold": 0.1}
      }

   .. list-table::
      :header-rows: 1
      :widths: 25 15 10 50

      * - Attribute
        - Type
        - Conv
        - Description
      * - ``execution_type``
        - string
        - M
        - When to run. The shipped backend accepts only ``now``; see the note below
      * - ``parameters``
        - object
        - O
        - Input parameters for the script
      * - ``proximity_response``
        - string
        - O
        - Co-location proof token

   .. note::

      The built-in script backend supports only ``now``. Other execution types
      (``on_restart``, ``now_and_on_restart``, ``once_on_restart``) require a
      plugin-provided ScriptProvider and will return 400 ``invalid-parameter``
      if not supported.

   Response: **202 Accepted** with ``Location`` header pointing to the execution status.

Get Execution Status
~~~~~~~~~~~~~~~~~~~~

``GET /api/v1/{entity_type}/{entity_id}/scripts/{script_id}/executions/{execution_id}``
   Poll the status of a script execution.

   Status values: ``prepared``, ``running``, ``completed``, ``failed``, ``terminated``

Terminate Execution
~~~~~~~~~~~~~~~~~~~

``PUT /api/v1/{entity_type}/{entity_id}/scripts/{script_id}/executions/{execution_id}``
   Send a termination action to a running execution.

   **Request Body:**

   .. code-block:: json

      {"action": "stop"}

   Action values: ``stop`` (SIGTERM), ``forced_termination`` (SIGKILL, also after a ``stop`` the script ignored).

Delete Execution
~~~~~~~~~~~~~~~~

``DELETE /api/v1/{entity_type}/{entity_id}/scripts/{script_id}/executions/{execution_id}``
   Remove a completed/terminated execution resource. Returns **204 No Content**.
   Returns **409** if the execution is still running, or was stopped and its process has not exited yet.

Triggers
--------

Triggers provide condition-based push notifications for resource changes via
Server-Sent Events (SSE). Unlike cyclic subscriptions - which poll a resource
at a fixed interval and push every sample - triggers evaluate a condition
against each change and only fire when the condition is met.

**Key differences from Cyclic Subscriptions:**

- Cyclic subscriptions push data at a fixed interval (``fast``/``normal``/``slow``)
  regardless of whether the value changed
- Triggers are event-driven: they only fire when a specific condition is satisfied
  (e.g., value changed, entered a range, reached a threshold)
- Triggers support persistence across gateway restarts (``persistent: true``)
- Triggers can be one-shot (fire once, then auto-terminate) or multishot (continuous)

**Supported entity types:** ``/areas``, ``/components``, ``/apps``, ``/functions``

.. note::

   **ros2_medkit extension:** SOVD defines triggers for apps and components only.
   ros2_medkit extends trigger support to areas and functions, allowing
   hierarchy-scoped monitoring. Area-level triggers catch changes from all
   descendant entities within the area.

A trigger belongs to its entity by type and id, as every entity route does:
an area and a function that share an id are two entities, so a change of the
area does not fire the function's triggers, and the function's routes neither
list nor read, change or delete the area's. Through the hierarchy a trigger
catches the changes of the apps under its entity. A software update's status
names no entity of a type - only its update id - and is matched by that id.

A fault event reaches a trigger on ``/{entity-path}/faults`` when the record is
in the entity's fault scope (see Faults Endpoints) - the rule by which
``GET /{entity-path}/faults?status=all`` lists the record. Status does not
matter: confirm, update, clear and heal events are all scoped this way, and the
payload's ``status`` tells a clear (``CLEARED``) from a heal (``HEALED``). The
trigger's condition then decides whether the event fires.

A second rule matches a reporting source that is a bare id (no ``/``), as an
external app or component reports under its own id. Such a source fires the
triggers of each entity, of any type, whose id it is, and of the components,
areas and functions above an app with that id: a component's direct apps, an
area's components' direct apps, a function's hosting apps. The walk goes no
further: it does not enter subareas, and it does not reach a function through a
component that hosts it. A bare id that no entity holds yet fires the triggers
of that id, so a trigger restored before discovery still sees it. This rule
adds to the fault scope, so a trigger can fire for a fault its entity does not
list: a fault reported under ``temp_sensor`` fires a trigger on
``/apps/temp_sensor/faults`` even where ``GET /apps/temp_sensor/faults?status=all``
does not list it.

Changes of every collection reach the triggers through one gateway-wide queue
of up to 10000 changes. Past that bound the oldest change is dropped and
logged, and no trigger sees it.

**Observable resource collections:**

- ``data`` - Topic data changes (driven by ``TriggerTopicSubscriber``)
- ``faults`` - Fault state transitions (created, updated, cleared)
- ``operations`` - Operation execution completions
- ``updates`` - Software update status changes
- ``logs`` - Log entries (x-medkit extension). A trigger checks each entry by
  the rule ``GET /{entity}/logs`` lists by: the logger name is one of the
  entity's log sources, in slash or dot form, and the entry's numeric level is
  at or above the entity's ``severity_filter``. The check runs when the gateway
  dispatches the change, against the entity's scope and ``severity_filter`` at
  that moment, not when the entry arrived. Limits:

  - An entry the log buffer's distinct-logger cap drops fires nothing.
  - A change the gateway-wide queue drops fires nothing. After such an
    overflow, a waiting entry logged at a level between the named ones can be
    compared by its severity name instead of its level: the gateway keeps
    those exact levels for the last 20000 such entries, dropped ones included.
  - A trigger keeps at most 100 events that no client has read and drops the
    oldest.
  - With a ``LogProvider`` plugin, ``GET /{entity}/logs`` returns what the
    plugin returns. The trigger still checks only the entries the gateway takes
    from ``/rosout`` (in observer mode also those the plugin keeps out of the
    log buffer). In full-ingestion mode the gateway takes no entries from
    ``/rosout``.
  - A persistent trigger restored before its entity is discovered checks,
    once the entity is discovered, the entries ``GET /{entity}/logs`` lists at
    that moment (at most the entity's ``max_entries``) other than markers, then
    the entries that follow. If that listing fails, for example in a
    ``LogProvider`` plugin, the next sweep or entry tries again.

  The entry a trigger's ``log_settings`` writes when it fires (the marker)
  fires no ``logs`` trigger: not its own trigger, not another trigger on the
  same entity or on an entity above or below it. The gateway knows the marker
  by how it was written, so a ``/rosout`` entry with the same text still fires.
  The marker is logged under the trigger's entity id as logger name, and
  ``GET /{entity}/logs`` lists it where that name is one of the entity's log
  sources, for example on an app bound to a root-namespace node of that name.

Create Trigger
~~~~~~~~~~~~~~

``POST /api/v1/{entity_type}/{entity_id}/triggers``
   Create a new condition-based trigger.

   Response: **201 Created** with a ``Location`` header pointing to the new
   trigger.

   **Request Body:**

   .. code-block:: json

      {
        "resource": "/api/v1/apps/temp_sensor/data/powertrain%2Fengine%2Ftemperature",
        "trigger_condition": {
          "condition_type": "LeaveRange",
          "lower_bound": 20.0,
          "upper_bound": 80.0
        },
        "path": "/data",
        "protocol": "sse",
        "multishot": true,
        "persistent": false,
        "lifetime": 300,
        "log_settings": {
          "severity": "warning",
          "marker": "Temperature threshold exceeded"
        }
      }

   **Fields:**

   .. list-table::
      :header-rows: 1
      :widths: 20 10 70

      * - Field
        - Required
        - Description
      * - ``resource``
        - Yes
        - Full SOVD resource URI to observe (e.g. ``/api/v1/apps/{id}/data/{topic}``,
          ``/api/v1/apps/{id}/faults``, ``/api/v1/areas/{id}/faults``).
          Must reference the same entity as the route. The path after the
          collection is percent-decoded as a GET path is, and
          ``observed_resource`` echoes the URI as sent. A data trigger binds
          to the first topic of the entity whose name equals the decoded path
          or ends with it, so ``.../data/temperature`` binds to
          ``/powertrain/engine/temperature``. As in GET, the item may carry
          its own leading slash (``.../data/%2Fpowertrain%2Fengine%2Ftemperature``).
          When the data list of a plugin-owned entity can be read and is not
          empty, a name missing from it is refused with 400. A plugin item with no topic
          delivers events only on a host that polls plugin items (see the
          gateway README); the ROS 2 gateway node does not poll, so there
          such a trigger is accepted and delivers no event.
      * - ``trigger_condition``
        - Yes
        - Object with ``condition_type`` and condition-specific parameters.
          See `Trigger Conditions`_ below.
      * - ``path``
        - No
        - JSON Pointer within the resource payload to evaluate. When set, the
          condition is evaluated against the value at this path instead of the
          full payload.
      * - ``protocol``
        - No
        - Transport protocol. Only ``"sse"`` is supported. Default: ``"sse"``.
      * - ``multishot``
        - No
        - If ``true``, the trigger fires repeatedly. If ``false``, the trigger
          auto-terminates after the first event. Default: ``false``.
      * - ``persistent``
        - No
        - If ``true``, the trigger survives gateway restarts (when
          ``on_restart_behavior`` is ``"restore"``). Default: ``false``.
      * - ``lifetime``
        - No
        - Time-to-live in seconds. The trigger auto-terminates after this
          duration. Must be a positive integer. Omit for no expiry.
      * - ``log_settings``
        - No
        - Log entry (the marker) written to the gateway's log buffer each time
          the trigger fires. Accepts ``severity`` (log level: ``debug``,
          ``info``, ``warning``, ``error``, ``fatal``; default: ``info``) and
          ``marker`` (descriptive message text; default: ``"Trigger fired"``).
          The log entry includes trigger metadata (trigger ID, condition type,
          resource URI). ``GET /{entity}/logs`` lists the marker where its
          logger name, the trigger's entity id, is one of the entity's log
          sources; it fires no ``logs`` trigger.

   **Response 201 Created:**

   .. code-block:: json

      {
        "id": "trig_001",
        "status": "active",
        "observed_resource": "/api/v1/apps/temp_sensor/data/powertrain%2Fengine%2Ftemperature",
        "event_source": "/api/v1/apps/temp_sensor/triggers/trig_001/events",
        "protocol": "sse",
        "trigger_condition": {
          "condition_type": "LeaveRange",
          "lower_bound": 20.0,
          "upper_bound": 80.0
        },
        "multishot": true,
        "persistent": false,
        "lifetime": 300
      }

   **Error Responses:**

   - **400** ``invalid-parameter`` - Missing or invalid ``resource``, ``trigger_condition``,
     ``condition_type``, ``lifetime``, or condition-specific parameters
   - **400** ``x-medkit-invalid-resource-uri`` - Malformed resource URI or path traversal
   - **400** ``x-medkit-entity-mismatch`` - Resource URI references a different entity than
     the route
   - **501** ``not-implemented`` - The gateway does not serve the resource the trigger watches
   - **503** ``service-unavailable`` - Maximum trigger capacity reached
     (configurable via ``triggers.max_triggers``)

List Triggers
~~~~~~~~~~~~~

``GET /api/v1/{entity_type}/{entity_id}/triggers``
   List all triggers for an entity.

   **Response 200:**

   .. code-block:: json

      {
        "items": [
          {
            "id": "trig_001",
            "status": "active",
            "observed_resource": "/api/v1/apps/temp_sensor/faults",
            "event_source": "/api/v1/apps/temp_sensor/triggers/trig_001/events",
            "protocol": "sse",
            "trigger_condition": {"condition_type": "OnChange"},
            "multishot": true,
            "persistent": false,
            "lifetime": 300
          }
        ]
      }

Get Trigger
~~~~~~~~~~~

``GET /api/v1/{entity_type}/{entity_id}/triggers/{trigger_id}``
   Get details of a single trigger.

   **Response 200:** Same schema as creation response.

   - **404** ``resource-not-found`` - Trigger not found or belongs to a different entity

Update Trigger
~~~~~~~~~~~~~~

``PUT /api/v1/{entity_type}/{entity_id}/triggers/{trigger_id}``
   Update the lifetime of an existing trigger. Updating ``lifetime`` resets the
   expiry timer from the current time.

   **Request Body:**

   .. code-block:: json

      {
        "lifetime": 600
      }

   **Response 200:** Updated trigger object (same schema as creation response).

   - **400** ``invalid-parameter`` - Missing or invalid ``lifetime``
   - **404** ``resource-not-found`` - Trigger not found

Delete Trigger
~~~~~~~~~~~~~~

``DELETE /api/v1/{entity_type}/{entity_id}/triggers/{trigger_id}``
   Remove a trigger. Any active SSE connection for this trigger is closed.

   - **204** No Content - Trigger deleted
   - **404** ``resource-not-found`` - Trigger not found

Trigger Events (SSE Stream)
~~~~~~~~~~~~~~~~~~~~~~~~~~~

``GET /api/v1/{entity_type}/{entity_id}/triggers/{trigger_id}/events``
   SSE event stream for a trigger. Connect to receive events when the trigger
   condition is met. The stream sends keepalive comments every 15 seconds.

   **Response Headers:**

   .. code-block:: text

      Content-Type: text/event-stream
      Cache-Control: no-cache

   **Frame format:**

   Each event is one SSE frame carrying an ``id:`` field and a ``data:`` field
   holding the JSON ``TriggerEventFrame``:

   .. code-block:: text

      id: 2873301455120
      data: {"timestamp":"2026-03-19T10:30:00.250Z","payload":{"data":{"data":85.5}}}

   The id is the trigger's own sequence, not a count on this connection: it
   starts at a random point for each trigger in each gateway run and goes up
   by one per event the trigger fires. Every open stream of a trigger gets
   every event: each connection reads the trigger's events at its own
   position, and no connection takes an event from another. A stream opened
   without ``Last-Event-ID`` starts with an id-only block (``id: <n>`` and a
   blank line; no event fires in an ``EventSource``), ``n`` being the newest
   id any stream sent, so a client has a cursor before the first event, and
   gets the events after it: those that fired while no stream was open, then
   the new ones. A stream opened with ``Last-Event-ID`` first replays the
   events after that id. When more than 100 events fired after ``n`` or after
   the ``Last-Event-ID``, the stream first sends an events-lost frame (below)
   with the count of the events the trigger no longer holds, then the 100 it
   holds. An id from an earlier gateway run starts the stream with an
   events-lost frame and then goes on from the newest event. Events the
   client never got are gone, so re-read the resource for its current value.

   A brief disconnect does not by itself lose events. Each trigger keeps its
   newest 100 events, filled as conditions fire whether or not a client is
   attached, so a client that reconnects with its ``Last-Event-ID`` (an
   ``EventSource`` sends it on its own) gets the events it missed, and one
   that reconnects without it gets those no stream sent yet.

   The events are in memory and belong to the trigger's lifetime, not to a
   connection, so anything that ends or resets the trigger takes them with
   it. Known cases: past 100, the oldest is discarded (a stream that had not
   read it sends an events-lost frame with the count); a single-shot
   trigger terminates on firing, after which its stream answers ``404``; the
   ``lifetime`` expiring discards the trigger's whole state; deleting the
   trigger, or restarting the gateway, does the same. Restart loses the
   events even for a ``persistent`` trigger - persistence stores the trigger
   and its last observed value, never its events; a client reconnecting with
   its old ``Last-Event-ID`` gets an events-lost frame. Treat the buffer as a
   convenience across a reconnect, not as a delivery guarantee; if you need
   one, poll the underlying resource rather than relying on the stream.

   While no event is pending, the stream sends a comment line rather than a
   frame, every 15 seconds:

   .. code-block:: text

      :keepalive

   **TriggerEventFrame fields:**

   - ``timestamp`` (string) - ISO 8601 timestamp of when the event was generated
   - ``payload`` (object) - The observed resource's value at the moment the
     condition fired - the whole value, not the ``path`` sub-document the
     condition was evaluated against. Absent when ``error`` is present.
   - ``error`` (object) - Events were lost. Absent when ``payload`` is
     present. ``error_code`` is ``vendor-error``, ``vendor_code``
     ``x-medkit-events-lost``, and ``message`` says how: more than 100 events
     fired before this stream read them (with the count), or the trigger no
     longer holds the events after the ``Last-Event-ID``. The frame has no
     ``id:`` and the stream stays open.

   .. code-block:: text

      data: {"timestamp":"2026-03-19T10:31:00.000Z","error":{"error_code":"vendor-error","vendor_code":"x-medkit-events-lost","message":"5 event(s) lost: more fired than the 100 the trigger's log holds before the client read them."}}

   A condition that fired gives a ``payload`` frame; a resource that cannot
   be read simply produces no frame. The *cyclic subscription* stream reports
   a failed sample inline instead - see ``SubscriptionEventFrame``.

   Breaking changes: the ``id:`` no longer counts from 1 on each connection
   (it is the trigger's sequence, from a random start); the route now reads
   ``Last-Event-ID``; a stream opened without it starts with an id-only block;
   and a frame can now carry ``error`` instead of ``payload``.

   The stream closes when:

   - The trigger's ``lifetime`` expires
   - The trigger is deleted
   - A one-shot trigger fires (``multishot: false``)
   - The client disconnects
   - The gateway shuts down
   - Maximum SSE client limit is reached (503 on connect)

   **Example:**

   .. code-block:: bash

      curl -N http://localhost:8080/api/v1/apps/temp_sensor/triggers/trig_001/events

   - **404** ``resource-not-found`` - Trigger not found or expired
   - **503** ``service-unavailable`` - Maximum SSE client limit reached

Trigger Conditions
~~~~~~~~~~~~~~~~~~

The ``trigger_condition`` object in the creation request specifies when the
trigger fires. Four standard condition types are supported:

.. list-table::
   :header-rows: 1
   :widths: 18 32 50

   * - Condition Type
     - Parameters
     - Behavior
   * - ``OnChange``
     - (none)
     - Fires whenever the current value differs from the previous value.
       First evaluation always fires.
   * - ``OnChangeTo``
     - ``target_value`` (any JSON value, required)
     - Fires when the current value equals the target AND differs from the
       previous value. First evaluation checks target only.
   * - ``EnterRange``
     - ``lower_bound`` (number, required), ``upper_bound`` (number, required)
     - Fires when a numeric value transitions from outside the inclusive range
       [lower_bound, upper_bound] to inside it. Requires a previous value
       (first evaluation does not fire).
   * - ``LeaveRange``
     - ``lower_bound`` (number, required), ``upper_bound`` (number, required)
     - Fires when a numeric value transitions from inside the inclusive range
       [lower_bound, upper_bound] to outside it. Requires a previous value
       (first evaluation does not fire).

Plugins can register custom condition evaluators with ``x-`` prefixed names
(e.g., ``x-threshold-count``) via the ``ConditionRegistry``.

Configuration
~~~~~~~~~~~~~

Configure triggers in ``gateway_params.yaml``:

.. code-block:: yaml

   ros2_medkit_gateway:
     ros__parameters:
       triggers:
         # Enable/disable the trigger subsystem (default: true)
         # When false, trigger endpoints answer 404 x-medkit-resource-not-supported
         enabled: true

         # Maximum concurrent triggers across all entities (default: 1000)
         # Returns HTTP 503 when this limit is reached
         max_triggers: 1000

         # Behavior on gateway restart for persistent triggers
         # "reset": Clear all triggers on restart (default)
         # "restore": Reload persistent triggers from storage
         on_restart_behavior: "reset"

         # Trigger persistence storage
         storage:
           # Path to SQLite database for persistent triggers
           # Empty string = in-memory only (default)
           # Example: "/var/lib/ros2_medkit/triggers.db"
           path: ""

Persistence
~~~~~~~~~~~

Triggers created with ``"persistent": true`` are stored in a SQLite database.
On gateway restart, their behavior depends on the ``on_restart_behavior``
configuration:

- **reset** (default): All triggers are cleared on restart, regardless of
  the ``persistent`` flag. This is the safest option for development.
- **restore**: Persistent triggers are reloaded from the database. Their
  ``previous_value`` state is preserved, allowing range-based conditions
  (EnterRange, LeaveRange) to evaluate correctly without losing context.

Non-persistent triggers are always cleared on restart.

Restore happens once, while the gateway starts. The number of triggers it put
back is logged, so a restart that restored fewer than expected is visible in
the gateway log rather than only in a later 404.

The gateway also removes triggers whose entity has left discovery. A restored
trigger is exempt from that until its entity has been discovered at least once:
immediately after a restart nothing has been discovered yet, and an entity that
has merely not been reported yet has not disappeared. A restored trigger whose
entity never appears stays listed and can be deleted through the API.

A restored ``data`` trigger re-resolves its topic from the entity cache rather
than from the topic name it was stored with, and that attempt is governed by
the same rule as the record: while the entity has never been discovered the
attempt keeps running and never gives up, so a trigger whose entity takes
minutes to appear still subscribes and still fires. The gateway logs a warning
naming the trigger once the entity has been missing for longer than the
resolution budget, so an entity that never appears is visible rather than
silent. Once the entity has been discovered, the budget applies as usual and a
resource path that still cannot be resolved to a topic is given up on with a
warning naming the trigger.

Fault Triggers (threshold rules)
--------------------------------

Fault triggers are runtime threshold rules on an app's discovered data points:
the engine polls each rule's value and reports a fault while the value stays
crossed (level-triggered), then auto-clears it when the value recovers. They
are a sibling of the SOVD notification ``/triggers`` collection above and never
overload it; rules persist to a JSON store and survive a restart.

The routes are part of the generated OpenAPI spec (``/api/v1/docs``, tag
``FaultTriggers``), so generated clients and Swagger UI discover them the same
way as every other endpoint.

The engine runs only when ``fault_triggers.enabled`` is true *and* at least one
plugin is loaded. Without it ``fault-triggers`` is not supported: the routes
answer ``404`` ``x-medkit-resource-not-supported``, which a client tells apart
from "no such app or rule" (``entity-not-found``, ``resource-not-found``), and
are left out of the document and the app's capabilities.

The gateway answers HTTP before it starts the engine. In that short window at
startup (well under a second) the routes answer ``503``
``service-unavailable`` with ``Retry-After: 1``; retry, and the routes then
answer as described here.

A rule reads its value from whichever source the owning plugin serves the app's
``/data`` through: the plugin's data provider first, its own vendor data route
only when it exposes no provider. Rule evaluation and the create-time data-point
check use the same resolution in the same order, so a point that validates on
create is one the engine can read. A rule the engine cannot read holds its state
rather than firing on a stale value, which is also what it does while the app's
link reports itself down.

``GET /api/v1/apps/{app_id}/fault-triggers``
   List the app's rules. The owning app is the one in the path; it is not
   repeated in the item, and neither is the engine's internal cross latch.

   .. code-block:: json

      {
        "items": [
          {
            "id": "ftr_1",
            "data_name": "level",
            "operator": ">=",
            "threshold": 80.0,
            "fault_code": "TANK_OVERFILL",
            "severity": "CRITICAL",
            "active": true
          }
        ]
      }

``POST /api/v1/apps/{app_id}/fault-triggers``
   Create a rule. Required: ``data_name``, ``operator`` (``>``, ``<``, ``>=``,
   ``<=``, ``==``), ``threshold`` (number), ``fault_code``, ``severity``
   (``INFO``/``WARNING``/``ERROR``/``CRITICAL``). Optional: ``active``
   (default ``true``). Returns ``201`` with the created rule and a ``Location``
   header pointing to it.

   Validation: ``400`` (``invalid-parameter``) for missing/invalid fields or a
   ``data_name`` the app does not expose (when enumerable); ``404``
   (``entity-not-found``) when the app itself was never discovered; ``409``
   (``precondition-not-fulfilled``) when the ``fault_code`` is already used by
   another rule on ANY app - the engine keeps one rule per code across every
   app, so a code another app's rule already claims is refused. The error names
   the rule and the app that holds it.

``DELETE /api/v1/apps/{app_id}/fault-triggers/{trigger_id}``
   Remove a rule (``204``). A fault currently asserted by the rule is cleared;
   the correlation cascade is skipped so the clear stays scoped to the rule's
   own fault.

.. _rate-limiting:

Rate Limiting
-------------

The gateway supports token-bucket-based rate limiting to protect endpoints from abuse. Rate limiting is disabled by default and can be enabled via configuration parameters.

Configuration
~~~~~~~~~~~~~

You can configure global and per-client RPM (requests per minute) limits:

- ``rate_limiting.enabled``: ``true`` to enable.
- ``rate_limiting.global_requests_per_minute``: Overarching limit across all clients.
- ``rate_limiting.client_requests_per_minute``: Limit per individual client IP.

Endpoint limits can also be overridden with patterns:

- ``rate_limiting.endpoint_limits``: List of ``"pattern:rpm"`` strings. For example, ``["/api/v1/*/*/operations/*/executions:10"]`` limits execution calls without affecting other data endpoints.

Response Headers
~~~~~~~~~~~~~~~~

Every request that reaches the gateway's handler spends allowance, ``OPTIONS`` included, except a CORS preflight: an ``OPTIONS`` request that carries ``Access-Control-Request-Method``, with CORS on. A preflight is answered before rate limiting and authentication and is not metered. With CORS off such a request is metered like any other. Any other ``OPTIONS`` request is an ordinary request to its route, metered and authenticated like any other. Requests the HTTP layer refuses before the handler (``400`` for a request that does not parse, ``414``, ``416`` for a bad ``Range``) are not metered. A ``413`` is not on that list: the body is read after the limiter has run, so an oversized body spends allowance and can get a ``429`` or ``401`` first.

A route needs no authentication when it is under ``/auth/*`` (always), when authentication is off or ``auth.require_auth_for`` is ``none`` (every route), for reads when ``auth.require_auth_for`` is ``write``, or when its method and exact path are listed in ``auth.public_routes`` (see :ref:`public-routes`). Under ``all`` every other route needs it, an unlisted ``/health`` included.

When rate limiting is enabled, the gateway includes the following HTTP response headers on a request from a caller that passed authentication and authorization, or that targets a route needing no authentication. A ``401`` or a ``403`` from RBAC carries none of them:

- ``X-RateLimit-Limit``: The effective RPM limit applied.
- ``X-RateLimit-Remaining``: Number of requests remaining in the current minute window.
- ``X-RateLimit-Reset``: Unix epoch time (in seconds) when the limit bucket resets.

Rejection (429 Too Many Requests)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

If a request exceeds the available tokens, the answer depends on the caller:

- No ``Authorization`` header on a route that needs authentication: ``401``, as for any anonymous caller, with no limiter headers. An ``Authorization`` header with an empty value counts as absent.
- A non-empty ``Authorization`` header on a route that needs authentication: ``429`` before the token is verified, with no ``Retry-After``, no ``X-RateLimit-*`` headers and an empty ``parameters`` object. A valid token gets the same answer.
- A route that needs no authentication: ``429`` with a ``Retry-After`` header indicating the number of seconds to wait before retrying, and the body below. A verified caller always sends ``Authorization``, so on a protected route it gets the bare ``429`` above.

Breaking changes: an anonymous caller on a protected route gets ``401`` where it got ``429``; a request with a non-empty ``Authorization`` value on a protected route over the limit, a valid token included, gets the bare ``429`` where it got the full one; ``X-RateLimit-*`` no longer appear on a ``401`` or on a ``403`` from RBAC; with CORS on, a plain ``OPTIONS`` request gets the answer of its route (``401``, ``404``) where it got ``204``, or where it got ``403`` for no or a disallowed ``Origin``; ``OPTIONS`` requests spend allowance.

**Example Response (full 429):**

.. code-block:: json

   {
     "error_code": "rate-limit-exceeded",
     "message": "Too many requests. Please retry after 10 seconds.",
     "parameters": {
       "retry_after": 10,
       "limit": 60,
       "reset": 1739612355
     }
   }

.. _rest-authentication:

Authentication Endpoints
------------------------

JWT-based authentication with Role-Based Access Control (RBAC).

The ``/auth/*`` endpoints, and the authentication middleware guarding every
other route, answer errors in the RFC 6749 section 5.2 shape rather than the
SOVD ``GenericError`` used everywhere else:

.. code-block:: json

   {
     "error": "invalid_grant",
     "error_description": "Refresh token is expired or unknown"
   }

All three accept the request body as ``application/x-www-form-urlencoded``,
the encoding RFC 6749 and RFC 7009 clients send, or as ``application/json``.
The media type is compared exactly and case-insensitively, parameters such as
``charset`` aside; any other answers ``400 invalid_request``. In a form body a
parameter without a value counts as omitted, a parameter the endpoint reads
must not appear twice, and malformed percent-encoding is refused, each with
``400 invalid_request`` (RFC 6749 section 3.1 and 3.2). A missing or empty
``grant_type`` is ``invalid_request``; an unknown one is
``unsupported_grant_type``.

All three authenticate the client (RFC 6749 section 2.3.1), in one of two ways:

* HTTP Basic: ``Authorization: Basic base64(client_id:client_secret)``. The id
  and the secret are form-urlencoded before base64, as RFC 6749 requires; for
  ids and secrets made of letters, digits and ``-._~`` that changes nothing.
* ``client_id`` and ``client_secret`` in the body.

Over plain HTTP the client secret travels in clear text: when clients
authenticate over a network, serve the gateway over HTTPS
(``gateway_https.launch.py``) or behind a TLS proxy.

A request that uses both methods, or carries more than one ``Authorization``
header, answers ``400 invalid_request``. Basic that does not decode or has an
empty id or secret, wrong credentials, an unknown or disabled client, and
missing credentials all answer ``401 invalid_client`` with one
``error_description``, so the answer does not tell whether a client id exists.
Every such answer carries
``WWW-Authenticate: Basic realm="ros2_medkit_gateway"``, credentials sent in the
body included (RFC 7235 section 3.1).
An ``Authorization`` header of another scheme is not client authentication and
is ignored. The served document declares HTTP Basic as the ``basic`` security
scheme. With authentication on, the three operations carry
``security: [{basic: []}, {}]``: Basic, or the credentials in the body. With it
off they answer 404 and carry no requirement.

Every answer the three handlers write, success or error, carries
``Cache-Control: no-store`` and ``Pragma: no-cache`` (RFC 6749 section 5.1).
Two answers are written before the handler and carry neither: the rate
limiter's ``429``, and the ``413`` the HTTP server can answer for an over-large
body, which has the ``GenericError`` body.

.. note::

   Changes for existing clients:

   * ``/auth/token`` and ``/auth/revoke`` need the client's credentials.
   * ``/auth/authorize`` without credentials answers ``401 invalid_client``, not ``400``.
   * An unknown, expired, revoked or foreign refresh token on ``/auth/token`` answers ``400``, not ``401``.
   * Revoking an access token answers ``400 unsupported_token_type``, not ``200``.
   * A missing ``grant_type`` answers ``invalid_request``, not ``unsupported_grant_type``.

The middleware lets these three endpoints through unauthenticated whatever
``require_auth_for`` says - a caller has to be able to obtain a token before it
has one. It also lets through every route listed in ``auth.public_routes`` (see
:ref:`public-routes`); under ``all``, a listed ``GET /api/v1/health`` answers a
caller without a valid token with the reduced ``200`` body. With authentication
on, the served OpenAPI document publishes the three auth endpoints with
``security: [{basic: []}, {}]``: Basic client credentials, or the credentials in
the body, and no token. Every other operation names the role the gateway's
permission table grants for its path, or carries ``security: []`` where
``require_auth_for`` admits it with no token or ``auth.public_routes`` lists its
path and that path has no parameters. A listed concrete path of a parameterized
route, such as ``GET /api/v1/apps/foo``, is open, but the ``/apps/{app_id}``
operation keeps its requirement (see ``auth.public_routes`` in
:doc:`/config/server`). Apart from that, ``GET /api/v1/docs`` is where a client
reads which role an endpoint needs. See
:ref:`rest-role-required` below. With authentication off, no operation carries
a ``security`` key.

.. seealso::

   :doc:`/tutorials/authentication` for configuration details.

.. _rest-role-required:

Which role an endpoint needs
----------------------------

Every route declares its weakest permitted caller where it is registered, and
that one declaration produces both the entries the middleware matches against
and the ``security`` requirement published for the operation. The served
document is therefore the reference: read
``paths.<path>.<method>.security[0].bearerAuth[0]`` from
``GET /api/v1/docs``.

The shape of the assignment:

* ``viewer`` - every ``GET`` the gateway itself serves, including the SSE
  streams, the bulk-data downloads and the capability descriptions. Routes a
  plugin mounts are the exception and are ``admin`` whatever their method (see
  below).
* ``operator`` - runtime writes: operation executions, clearing faults,
  publishing data, locks, cyclic subscriptions, triggers, fault-trigger rules,
  bulk-data upload and delete, starting and controlling script executions, and
  the ``start`` / ``restart`` / ``force-restart`` lifecycle transitions.
* ``configurator`` - changes to how the system is configured: configuration
  writes and resets, log configuration, script upload and delete, the
  ``/updates`` write verbs (register, prepare, execute, automated, delete -
  reading an update or its status is ``viewer``), and the ``shutdown`` /
  ``force-shutdown`` transitions.
* ``admin`` - everything above, plus every route mounted outside the route
  registry. That is what covers plugin-served routes, which no per-route
  declaration describes; they publish ``admin`` and nothing weaker reaches
  them.

Enforcement fails closed - a path no entry matches is refused - so the
published role is what the gateway demands rather than a separate claim about
it. What is enforced at all is a deployment setting: with ``auth.enabled``
false no role is published or checked, and with ``require_auth_for: write`` a
``GET`` is served without a token even though its operation names a role.

``POST /api/v1/auth/authorize``
   Authenticate with client credentials.

   **Request** (HTTP Basic client authentication):

   .. code-block:: text

      POST /api/v1/auth/authorize
      Authorization: Basic YWRtaW46YWRtaW5fc2VjcmV0X2tleQ==
      Content-Type: application/x-www-form-urlencoded

      grant_type=client_credentials

   or with the credentials in a JSON body:

   .. code-block:: json

      {
        "grant_type": "client_credentials",
        "client_id": "admin",
        "client_secret": "admin_secret_key"
      }

   **Response:**

   .. code-block:: json

      {
        "access_token": "eyJhbGciOiJIUzI1NiIs...",
        "token_type": "Bearer",
        "expires_in": 3600,
        "refresh_token": "dGhpcyBpcyBhIHJlZnJlc2g...",
        "scope": "admin"
      }

   Missing, wrong or unknown credentials answer ``401 invalid_client``. When
   revoked refresh tokens of the client fill
   ``auth.max_refresh_tokens_per_client``, the answer is ``429`` with
   ``Retry-After`` and ``"error": "temporarily_unavailable"``.

``POST /api/v1/auth/token``
   Exchange a refresh token for a new access token. The client authenticates,
   and the refresh token must have been issued to it.

   **Request:**

   .. code-block:: text

      POST /api/v1/auth/token
      Authorization: Basic YWRtaW46YWRtaW5fc2VjcmV0X2tleQ==
      Content-Type: application/x-www-form-urlencoded

      grant_type=refresh_token&refresh_token=dGhpcyBpcyBhIHJlZnJlc2g...

   The response has the shape of the ``/auth/authorize`` one, with the same
   ``refresh_token``. A refresh token that is unknown, expired, revoked or
   issued to another client answers ``400 invalid_grant`` (RFC 6749
   section 5.2). Client authentication failures answer ``401 invalid_client``.

``POST /api/v1/auth/revoke``
   Revoke a refresh token of the authenticated client and the access tokens
   minted from it (RFC 7009). ``token_type_hint`` is accepted; the token's own
   type decides the answer.

   * A token that does not verify here (bad signature, other issuer, not a
     JWT) answers ``200`` and is not recorded (RFC 7009 section 2.2).
   * An access token answers ``400 unsupported_token_type``: this gateway
     revokes refresh tokens only (RFC 7009 section 2.2.1).
   * A refresh token issued to another client answers ``400 invalid_grant``
     and is not recorded (RFC 7009 section 2.1).
   * A token with no login record here goes to a pool per client capped at
     ``auth.max_refresh_tokens_per_client``; when it is full the answer is
     ``503`` with ``Retry-After`` and ``"error": "temporarily_unavailable"``
     (RFC 7009 section 2.2.1), and nothing is recorded.

   **Request:**

   .. code-block:: text

      POST /api/v1/auth/revoke
      Authorization: Basic YWRtaW46YWRtaW5fc2VjcmV0X2tleQ==
      Content-Type: application/x-www-form-urlencoded

      token=dGhpcyBpcyBhIHJlZnJlc2g...&token_type_hint=refresh_token

   **Response:**

   .. code-block:: json

      {"status": "revoked"}

Vendor Extension Endpoints (Plugins)
-------------------------------------

Plugin-registered endpoints use the ``x-medkit-`` prefix following the SOVD vendor extension
mechanism. These endpoints are only available when the corresponding plugin is loaded
(see :doc:`/tutorials/linux-introspection`).

.. warning::

   The procfs plugin exposes process command lines (``/proc/{pid}/cmdline``) via HTTP.
   Command lines may contain sensitive data (API keys, passwords passed as arguments).
   Enable authentication when using the procfs plugin in production environments.

.. note::

   Vendor extension endpoints are registered dynamically by plugins. They do not appear in
   the ``GET /`` root endpoint list. Use entity capability responses (``GET /apps/{id}``,
   ``GET /components/{id}``) to discover available extensions via the ``capabilities`` field.

Linux Process Introspection (x-medkit-procfs)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Requires: ``procfs_introspection`` plugin.

``GET /api/v1/apps/{id}/x-medkit-procfs``
   Get process-level information for a single app.

   **Response 200:**

   .. code-block:: json

      {
        "pid": 1234,
        "ppid": 1,
        "state": "S",
        "exe": "/usr/bin/talker",
        "cmdline": "/usr/bin/talker --ros-args __node:=talker __ns:=/demo",
        "rss_bytes": 524288,
        "vm_size_bytes": 2097152,
        "threads": 4,
        "cpu_user_ticks": 1520,
        "cpu_system_ticks": 340,
        "cpu_user_seconds": 15.2,
        "cpu_system_seconds": 3.4,
        "uptime_seconds": 123.45
      }

   - **404:** Process not found (node not running or PID cache miss)
   - **503:** Failed to read process information

``GET /api/v1/components/{id}/x-medkit-procfs``
   Aggregate process info for all apps in the component. Processes are
   deduplicated by PID (multiple nodes in the same process appear once).

   **Response 200:**

   .. code-block:: json

      {
        "processes": [
          {
            "pid": 1234,
            "node_ids": ["talker", "listener"],
            "...": "same fields as app endpoint"
          }
        ]
      }

Systemd Unit Introspection (x-medkit-systemd)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Requires: ``systemd_introspection`` plugin and ``libsystemd``.

``GET /api/v1/apps/{id}/x-medkit-systemd``
   Get systemd unit information for the app's process.

   **Response 200:**

   .. code-block:: json

      {
        "unit": "ros2-talker.service",
        "unit_type": "service",
        "active_state": "active",
        "sub_state": "running",
        "restart_count": 2,
        "watchdog_usec": 5000000
      }

   ``restart_count`` and ``watchdog_usec`` are only meaningful for service units.
   For other unit types (timer, mount, etc.) they are always 0.

   - **404:** Process not found or not managed by a systemd unit
   - **503:** Failed to query systemd properties

``GET /api/v1/components/{id}/x-medkit-systemd``
   Aggregate systemd unit info for all apps in the component. Units are
   deduplicated by unit name.

   **Response 200:**

   .. code-block:: json

      {
        "units": [
          {
            "unit": "ros2-talker.service",
            "node_ids": ["talker", "listener"],
            "...": "same fields as app endpoint"
          }
        ]
      }

Container Introspection (x-medkit-container)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Requires: ``container_introspection`` plugin. Supports the unified cgroup
hierarchy (v2), the legacy one (v1), and hybrid hosts, under both the
``host`` and ``private`` cgroup namespace modes.

``GET /api/v1/apps/{id}/x-medkit-container``
   Get container information for the app's process.

   **Response 200:**

   .. code-block:: json

      {
        "container_id": "a1b2c3d4e5f6...",
        "runtime": "docker",
        "memory_limit_bytes": 1073741824,
        "memory_limit_state": "limited",
        "cpu_quota_us": 100000,
        "cpu_period_us": 100000,
        "cpu_quota_state": "limited"
      }

   Fields ``memory_limit_bytes`` and ``cpu_quota_us`` are present only when a limit is in
   force. ``cpu_period_us`` is present whenever the CPU limit was read at all, including
   when the quota is unlimited. ``memory_limit_state`` and ``cpu_quota_state`` are
   always present and carry one of ``limited``, ``unlimited``, ``unreadable`` or
   ``unavailable``, so a client can tell an unconstrained container from one whose limit
   files could not be read. ``cpu_quota_state`` covers the quota and its period together.

   ``cpu_quota_us`` is the CFS bandwidth limit. It does not reflect the set of CPUs the
   container is pinned to (``--cpuset-cpus``), which is visible only through
   ``sched_getaffinity()``; the effective CPU budget needs both.

   ``container_id`` is empty when the cgroup namespace hides it (``--cgroupns=private``
   reports the namespace root as the path). The container is still recognised from the
   markers its runtime leaves behind, and the limits are still reported.

   - **404:** Process not found or not running in a container
   - **503:** The cgroup of the process could not be determined at all

``GET /api/v1/components/{id}/x-medkit-container``
   Aggregate container info for all apps in the component. Containers are
   deduplicated by container ID.

   **Response 200:**

   .. code-block:: json

      {
        "containers": [
          {
            "container_id": "a1b2c3d4e5f6...",
            "node_ids": ["talker", "listener"],
            "...": "same fields as app endpoint"
          }
        ]
      }

x-medkit-topic-beacon
~~~~~~~~~~~~~~~~~~~~~

Provided by the ``ros2_medkit_topic_beacon`` plugin (not available when the
plugin is not loaded). Returns beacon metadata for an entity populated from
``MedkitDiscoveryHint`` messages published by the entity's node via a ROS 2
topic (push-based).

``GET /api/v1/apps/{id}/x-medkit-topic-beacon``

``GET /api/v1/components/{id}/x-medkit-topic-beacon``

**Example:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/engine_temp_sensor/x-medkit-topic-beacon

**Response (200 OK):**

.. code-block:: json

   {
     "entity_id": "engine_temp_sensor",
     "status": "active",
     "age_sec": 1.234,
     "stable_id": "",
     "display_name": "Engine Temperature Sensor",
     "transport_type": "shared_memory",
     "negotiated_format": "",
     "process_id": 12345,
     "process_name": "sensor_node",
     "hostname": "robot-1",
     "component_id": "powertrain",
     "function_ids": ["monitoring"],
     "depends_on": [],
     "metadata": {"custom_key": "custom_value"}
   }

**Status values:**

- ``active`` - Hint is within the configured ``beacon_ttl_sec``
- ``stale`` - Hint is past TTL but within ``beacon_expiry_sec``

**Notes:**

- ``age_sec`` is the elapsed time in seconds since the last hint was received.
- When no beacon data exists for an entity, the endpoint returns 404 with
  error code ``x-medkit-beacon-not-found`` (not an ``"unknown"`` status).

**Response Codes:**

- **200 OK** - Beacon data found and returned
- **404 Not Found** (code: ``ERR_ENTITY_NOT_FOUND``) - Entity does not exist
- **404 Not Found** (code: ``x-medkit-beacon-not-found``) - Entity exists but no beacon data received

x-medkit-param-beacon
~~~~~~~~~~~~~~~~~~~~~

Provided by the ``ros2_medkit_param_beacon`` plugin (not available when the
plugin is not loaded). Returns beacon metadata for an entity populated by
polling ROS 2 node parameters matching a configured prefix (pull-based).

``GET /api/v1/apps/{id}/x-medkit-param-beacon``

``GET /api/v1/components/{id}/x-medkit-param-beacon``

**Example:**

.. code-block:: bash

   curl http://localhost:8080/api/v1/apps/engine_temp_sensor/x-medkit-param-beacon

**Response (200 OK):**

The response schema is identical to ``x-medkit-topic-beacon``. See above for
the full field listing.

**Response Codes:**

- **200 OK** - Beacon data found and returned
- **404 Not Found** (code: ``ERR_ENTITY_NOT_FOUND``) - Entity does not exist
- **404 Not Found** (code: ``x-medkit-beacon-not-found``) - Entity exists but no beacon data received

Error Responses
---------------

Every error carries the SOVD ``GenericError`` body - a flat object, not a
nested ``error`` envelope:

.. code-block:: json

   {
     "error_code": "entity-not-found",
     "message": "Entity not found",
     "parameters": {
       "entity_id": "unknown_component"
     }
   }

``error_code`` and ``message`` are always present. ``parameters`` is
cause-specific and omitted when there is nothing to add.

A vendor-specific failure carries a **fourth** key. The gateway rewrites
``error_code`` to the sentinel ``vendor-error`` and moves the real
``x-medkit-*`` code into ``vendor_code``, so a generic SOVD client sees a code
it knows while the precise one stays available:

.. code-block:: json

   {
     "error_code": "vendor-error",
     "vendor_code": "x-medkit-gateway-shutdown",
     "message": "Gateway is shutting down"
   }

Match on ``error_code``, and on ``vendor_code`` when ``error_code`` is
``vendor-error``. Do not match on ``message`` - it is prose and changes.

The ``/auth/*`` endpoints are the one exception: they answer RFC 6749
section 5.2 ``{"error": "...", "error_description": "..."}`` instead, as does
the authentication middleware on the 401 and 403 it returns ahead of any
route. See :ref:`rest-authentication`.

Common Error Codes
~~~~~~~~~~~~~~~~~~

Standard SOVD codes appear in the response's ``error_code`` field.
Vendor-specific ``x-medkit-*`` codes are enveloped: the response carries
``error_code: "vendor-error"`` with the precise code in ``vendor_code``.

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Error Code
     - HTTP Status
     - Description
   * - ``entity-not-found``
     - 404
     - The requested entity does not exist
   * - ``resource-not-found``
     - 404
     - The requested resource (topic, service, parameter) does not exist
   * - ``operation-not-found``
     - 404
     - The named operation does not exist on this entity
   * - ``invalid-request``
     - 400
     - Malformed request body (not valid JSON, or not an object). The same code
       also appears below with a 409, on a lock acquire collision - read the
       status, not the code alone, to tell the two apart.
   * - ``invalid-parameter``
     - 400
     - A field or query parameter failed validation. ``parameters.parameter``
       names the offending one. A body that does not fit its schema, or data
       that does not fit its message type (see :ref:`message-json`), lists
       every field in ``parameters.fields`` instead, each item
       ``{"field": ..., "message": ...}``.
   * - ``collection-not-supported``
     - 400
     - This entity type does not serve the requested resource collection
   * - ``precondition-not-fulfilled``
     - 409
     - The request conflicts with current state (e.g. a duplicate
       ``fault_code`` on a fault-trigger rule)
   * - ``lock-broken``
     - 409
     - A guarded write was refused because another client holds a lock on the
       entity. ``parameters.lock_id`` names it.
   * - ``invalid-request``
     - 409
     - The request conflicts with the current state of the resource. This is
       **not** lock-specific - operations use it to refuse re-executing a
       running operation, for instance - so do not assume lock semantics or a
       lock-shaped ``parameters``. ``message`` identifies the conflict and
       ``parameters`` varies with it. For the lock cases and what each one
       carries, see :ref:`the lock refusal table <rest-lock-refusals>`. The
       same code also appears with 400 for a malformed body - see the row
       above.
   * - ``insufficient-access-rights``
     - 403
     - A lifecycle provider refused the transition (``AccessDenied``). Not a
       lock error - the lock routes never emit this code.
   * - ``forbidden``
     - 403
     - The caller is not the owner of the lock it tried to release or extend
       (``LockManager``'s ``lock-not-owner``).
   * - ``unauthorized``
     - 401
     - A 401 written without a body, for example by a plugin route, and filled
       in by the global error handler (see :ref:`rest-framework-error-bodies`).
       The authentication middleware's own 401 uses the RFC 6749 shape.
   * - ``payload-too-large``
     - 413
     - Upload exceeds the configured size limit, or the HTTP server refused an
       over-large body before the handler ran
   * - ``not-implemented``
     - 501
     - No backend is configured for the feature, or a cyclic subscription or
       trigger names a resource this gateway does not serve
   * - ``service-unavailable``
     - 503
     - A backing service (fault store, subscription manager) refused
   * - ``not-responding``
     - 504
     - The underlying ROS 2 entity did not respond in time; the outcome of
       the request is unknown
   * - ``rate-limit-exceeded``
     - 429
     - Client exceeded its request quota
   * - ``internal-error``
     - 500
     - Unhandled failure. ``parameters.details`` carries the cause.
   * - ``vendor-error``
     - varies
     - A vendor-specific failure; read ``vendor_code`` for the real code
   * - ``x-medkit-plugin-error``
     - 400-599
     - Plugin provider returned an error. Status varies by plugin. Message truncated to 512 chars.
   * - ``x-medkit-gateway-shutdown``
     - 503
     - Gateway is in the process of shutting down. **Do not retry against the same
       gateway instance** - the process is going away. Clients should fail over to
       another gateway or surface the outage to the operator.
   * - ``x-medkit-subscribe-failed``
     - 500
     - Could not create the underlying ROS 2 subscription (rcl error during slot
       creation). Transient: retry once after a short backoff. Persistent failure
       usually indicates a publisher type mismatch or a missing IDL package.
   * - ``x-medkit-resource-sample-failed``
     - n/a
     - A cyclic subscription's sampler could not read the resource on this
       tick. Delivered inside the SSE frame's ``error`` object, never as an
       HTTP status; the stream stays open and the next tick is retried.
   * - ``x-medkit-events-lost``
     - n/a
     - A trigger event stream lost events: more than the trigger's 100 held
       events fired before the stream read them, or the trigger no longer
       holds the events after the client's ``Last-Event-ID``. Delivered inside the
       SSE frame's ``error`` object, never as an HTTP status; the stream stays
       open. Re-read the resource for its current value.
   * - ``x-medkit-cold-wait-cap-exceeded``
     - 503
     - Too many concurrent /data callers are waiting on cold (publisher-but-no-data)
       topics. Retry with exponential backoff. ``params.cold_wait_cap`` carries the
       configured cap. Tune via ``data_provider.cold_wait_cap`` and
       ``data_provider.max_parallel_samples`` if this fires under normal load.
   * - ``x-medkit-ros2-topic-unavailable``
     - 404
     - The data resource names a topic the ROS 2 graph does not currently have
   * - ``x-medkit-ros2-service-unavailable``
     - 500
     - A ROS 2 service call backing an operation failed
   * - ``x-medkit-ros2-action-rejected``
     - 400
     - A ROS 2 action server rejected the goal
   * - ``x-medkit-ros2-action-unavailable``
     - 500
     - A ROS 2 action execution failed
   * - ``x-medkit-ros2-parameter-read-only``
     - 403
     - The configuration parameter is declared read-only on the node
   * - ``x-medkit-update-not-found``
     - 404
     - No update package with that id
   * - ``x-medkit-recording-not-found``
     - 404
     - The fault manager answered and holds no recording with that id. Sent by
       the recording manifest, file and delete routes only, and only in that case
   * - ``x-medkit-recording-unavailable``
     - n/a
     - The fault manager stores the recording but cannot look up its directory
       now. Sent in the ``x-medkit.errors`` entries of the rosbag listing,
       never as an HTTP status
   * - ``x-medkit-update-already-exists``
     - 400
     - An update package with that id is already registered
   * - ``x-medkit-update-in-progress``
     - 409
     - Another update is executing, or this one is being deleted
   * - ``x-medkit-update-not-prepared``
     - 400
     - ``execute`` was called before ``prepare`` completed
   * - ``x-medkit-update-not-automated``
     - 400
     - ``automated`` was requested on a package whose ``automated`` is false
   * - ``x-medkit-script-already-exists``
     - 409
     - A script with that id already exists
   * - ``x-medkit-managed-script``
     - 409
     - The script is manifest-managed and cannot be modified over REST
   * - ``x-medkit-script-running``
     - 409
     - The script has a running execution and cannot be deleted
   * - ``x-medkit-script-not-running``
     - 409
     - A control action was sent to an execution that is not running
   * - ``x-medkit-concurrency-limit``
     - 429
     - The script backend's concurrent-execution limit was reached
   * - ``x-medkit-script-too-large``
     - 413
     - The uploaded script exceeds the configured size limit
   * - ``x-medkit-ros2-node-unavailable``
     - 503
     - The node backing a configuration read or write did not answer in time
   * - ``x-medkit-invalid-resource-uri``
     - 400
     - A trigger or subscription ``resource`` URI does not parse
   * - ``x-medkit-entity-mismatch``
     - 400
     - A trigger or subscription ``resource`` URI names a different entity than
       the route it was posted to
   * - ``x-medkit-collection-not-supported``
     - 400
     - The ``resource`` URI names a collection triggers and subscriptions
       cannot observe
   * - ``x-medkit-collection-not-available``
     - 400
     - The ``resource`` URI names a collection this entity does not serve
   * - ``x-medkit-resource-not-supported``
     - 404
     - The gateway does not serve this resource at all: it is turned off
       (``<resource>.enabled``) or the feature behind it is not running.
       ``parameters.resource`` names it. See :ref:`Resources
       <config-resources>`
   * - ``x-medkit-unsupported-protocol``
     - 400
     - The requested subscription ``protocol`` has no registered transport
   * - ``x-medkit-peer-invalid-response``
     - 502
     - A peer answered a forwarded request and the answer is not served: a
       detail that describes another entity or type, a discovery answer past
       the JSON bounds, or an answer whose rewrite to the IDs served here grows
       by more than 10 MB. ``x-medkit-peer-unavailable`` says no peer answered
   * - ``x-medkit-peer-loop``
     - 508
     - A forwarded request came back to a gateway it had already passed
       through, would go to one, or passed through 16 gateways: the gateways
       aggregate each other. It is not forwarded again.

The table is kept complete by a check rather than by review:
``scripts/check_error_codes_documented.py`` (ctest
``gateway_error_codes_documented``) fails if any ``ERR_*`` declared in
``error_codes.hpp`` and named anywhere in the gateway's sources, its headers,
or an in-tree plugin is missing from **this table** - a mention elsewhere in
this guide does not count. So the claim it backs is exactly: every error code
this repository can put on the wire appears above.

What that check does not reach, and this sentence therefore does not claim: a
third-party plugin may raise codes declared nowhere in this repository, and the
statuses and descriptions in the third column are read from the emitters by
hand. One code is excluded by name in the script, with its reason -
``x-medkit-internal-forwarded``, a framework sentinel the error writer returns
on before rendering anything.

Several codes are reached by more than one internal cause. Locking is where
that matters most, because its outcomes are spread across five rows above;
this is every refusal the lock routes can produce:

.. _rest-lock-refusals:

.. list-table:: Lock refusals, by internal cause
   :header-rows: 1
   :widths: 26 12 24 38

   * - Internal cause
     - Status
     - ``error_code``
     - Notes
   * - ``lock-conflict``
     - 409
     - ``invalid-request``
     - Entity already locked. Carries ``existing_lock_id``; retryable with
       ``break_lock``
   * - ``lock-not-breakable``
     - 409
     - ``invalid-request``
     - What a ``break_lock`` retry returns when the held lock forbids it. Also
       carries ``existing_lock_id``
   * - ``lock-not-owner``
     - 403
     - ``forbidden``
     - Releasing or extending a lock held by another client
   * - ``lock-not-found``
     - 404
     - ``resource-not-found``
     - No lock on the entity, or it has expired
   * - ``invalid-expiration``
     - 400
     - ``invalid-parameter``
     - Expiration or extension exceeding the configured maximum. The
       non-positive branch never gets this far - the handler rejects it first
       with its own ``invalid-parameter``
   * - ``lock-required``
     - 409
     - ``invalid-request``
     - The entity's manifest requires a lock for this collection and the caller
       holds none. Carries ``details``, ``entity_id`` and ``collection``, and -
       unlike the two rows above - **no** ``existing_lock_id``, because no lock
       exists to name
   * - (guarded write)
     - 409
     - ``lock-broken``
     - A write refused because another client's lock covers the collection.
       Always carries ``entity_id`` and ``collection``; carries ``lock_id`` only
       when the blocking lock could be identified. Comes from the request
       handler rather than from ``LockManager``

Three refusals the manager can construct are shadowed by an earlier handler
check and so do not reach a client in that form: ``lock-disabled`` (with
locking off the lock routes answer ``404`` ``x-medkit-resource-not-supported``
before ``LockManager`` is consulted),
unknown scope, and non-positive expiration (``LockHandlers`` validates both
against the same vocabulary first and emits its own ``400``
``invalid-parameter``, with ``parameters.invalid_scope`` naming the offending
scope).

On ``PUT`` / ``DELETE .../locks/{lock_id}`` the ``404`` a client normally meets
is the handler's - it checks the lock exists and belongs to the entity before
delegating, and its body carries ``lock_id`` and ``entity_id``. The manager's
own parameter-free ``404`` is still reachable in the narrow window where the
lock expires between those two lookups.

.. _rest-range-rejection:

Range Rejection (416)
~~~~~~~~~~~~~~~~~~~~~

Every operation in the OpenAPI document declares **416 Range Not Satisfiable**,
including operations that have nothing to do with file downloads. This is not
over-declaration. The HTTP layer parses the ``Range`` header before routing the
request, so a syntactically invalid ``Range`` is rejected before any handler
runs - on any path, including paths that do not exist:

.. code-block:: bash

   $ curl -i -H 'Range: furlongs=1-2' http://localhost:8080/api/v1/health
   HTTP/1.1 416 Range Not Satisfiable

The body is the usual ``GenericError`` shape, which is why the document
declares it as such rather than as a body-less response: the HTTP layer itself
writes 416 with an empty body, and the gateway's global error handler then
fills any body-less error response with a ``GenericError``.

Only the bulk-data download routes and the recording file routes declare a
``Range`` *request* parameter, because they are the only routes where sending
one is useful. 416 is
nevertheless reachable everywhere.

416 is not the only status answered this way - see the next section.

.. _rest-framework-error-bodies:

Framework-Produced Error Bodies
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Some errors are answered by the HTTP layer itself, before any gateway handler
runs and sometimes before routing. cpp-httplib produces these with an **empty
body**, and the gateway's global error handler then fills any body-less error
response with a ``GenericError`` so that clients always receive the same
envelope. Statuses reaching a client this way include:

- **400** - malformed request line or headers, an unsupported method, or an
  unparseable ``multipart/form-data`` boundary: ``invalid-request``
- **404** - no route matches the path: ``resource-not-found``
- **413** - an over-large body, refused before the handler runs:
  ``payload-too-large``
- **414** - request line over 8192 bytes: ``invalid-request``
- **416** - unparseable ``Range`` header (see :ref:`rest-range-rejection`):
  ``invalid-request``

The ``error_code`` follows the status: a status with its own code in
`Common Error Codes`_ gets that code, any other 4xx gets ``invalid-request``
and a 5xx gets ``internal-error``. The ``message`` is the HTTP reason phrase
(``Payload Too Large``), and ``parameters.status`` repeats the status. These
bodies say only what the HTTP layer decided, not why; the codes a handler
raises carry more.

Plugin Entity Delegation
~~~~~~~~~~~~~~~~~~~~~~~~

Entities created by gateway plugins (via ``IntrospectionProvider``) have their
data, operations, and faults requests transparently routed to the owning plugin's
``DataProvider``, ``OperationProvider``, or ``FaultProvider``. The response format
is determined by the plugin. If the plugin returns an error, the response uses the
``x-medkit-plugin-error`` vendor code with an ``entity_id`` parameter identifying
the affected entity. See :doc:`/tutorials/plugin-system` for details on per-entity
provider routing.

URL Encoding
------------

Topic and parameter paths containing ``/`` must be URL-encoded:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Original Path
     - URL Encoded
   * - ``/powertrain/engine/temperature``
     - ``powertrain%2Fengine%2Ftemperature``
   * - ``/chassis/brakes/command``
     - ``chassis%2Fbrakes%2Fcommand``

.. _sovd-compliance:

SOVD Compliance
---------------

The gateway implements a **pragmatic subset** of the SOVD (Service-Oriented Vehicle
Diagnostics) standard. We follow SOVD where it matters for interoperability -
endpoint contracts, data model, entity hierarchy - but extend it where ROS 2
use cases benefit.

**SOVD-Aligned Capabilities:**

- Discovery (``/areas``, ``/components``, ``/apps``, ``/functions``)
- Data access (``/data``) with topic sampling and JSON serialization
- Operations (``/operations``, ``/executions``) with async action support
- Configurations (``/configurations``)
- Faults (``/faults``) with ``environment_data`` and SOVD status object
- Logs (``/logs``) with severity filtering and per-entity configuration
- Bulk Data (``/bulk-data``) with custom categories and rosbag downloads
- Software Updates (``/updates``) with async prepare/execute lifecycle
- Cyclic Subscriptions (``/cyclic-subscriptions``) with SSE-based delivery
- Scripts (``/scripts``) with upload, execution, and lifecycle management
- Triggers (``/triggers``) with condition-based push notifications

**Pragmatic Extensions:**

The SOVD spec defines resource collections only for apps and components. ros2_medkit
extends this to areas and functions where aggregation makes practical sense.

The matrix below transcribes ``EntityCapabilities::for_type``, which drives the
collection check in ``validate_collection_access_typed``. It is **not** where
the ``capabilities`` array of ``GET /{entity-type}/{id}`` comes from: that array
is built from a second, independent list, the ``CapabilityBuilder::Capability``
vector each handler in ``discovery_handlers.cpp`` assembles. The two surfaces
overlap but are not the same set - the component array also carries ``status``,
``subcomponents``, ``hosts`` and ``depends-on``, and the area array
``subareas``, ``contains`` and ``components``, none of which are resource
collections and so none of which appear in the table.

Nor is it what an entity's ``/docs`` sub-document lists. That document is a
projection of the routes the gateway registers (see `Capability Description
(OpenAPI Docs)`_ below), so a collection appears there when a route answers it
and not otherwise - the table cannot make it appear or disappear.

The transcription is by hand. What is checked mechanically is the property the
table exists to describe:
``test_openapi_contract::test_every_advertised_collection_is_served`` takes the
first discovered entity of each type, follows every non-templated ``href`` in
its ``capabilities`` array **and** every path in its ``/docs`` sub-document that
declares a ``GET`` against a live gateway, and fails on a 404 - so it covers
both surfaces, including where they disagree. Paths with no ``GET`` are skipped
because a 404 there says nothing: ``PUT /{type}/{id}/status/restart`` has no GET
to answer. Its fixture discovers no areas, so the Areas column below is covered
by the ``EntityCapabilities`` unit tests instead, which assert the per-type
lists directly. ``501`` is a served answer, not a missing one: see
``data-categories`` and ``data-groups`` below.

Collections named by the SOVD standard that the gateway does **not** serve
per entity - ``data-lists``, ``modes`` and ``communication-logs`` - are absent
from the table and from every capability list. ``updates`` is server-scoped
only (``/api/v1/updates``), never mounted under an entity.

.. list-table:: Resource Collection Support Matrix
   :header-rows: 1
   :widths: 20 16 16 16 16 16

   * - Resource
     - Areas
     - Components
     - Apps
     - Functions
     - SOVD Spec
   * - data
     - aggregated
     - yes
     - yes
     - aggregated
     - apps, components
   * - data-categories
     - 501
     - 501
     - 501
     - 501
     - apps, components
   * - data-groups
     - 501
     - 501
     - 501
     - 501
     - apps, components
   * - operations
     - aggregated
     - yes
     - yes
     - aggregated
     - apps, components
   * - configurations
     - aggregated
     - yes
     - yes
     - aggregated
     - apps, components
   * - faults
     - aggregated
     - yes
     - yes
     - aggregated
     - apps, components
   * - logs
     - prefix match
     - prefix match
     - exact match
     - from hosts
     - apps, components
   * - bulk-data
     - read-only
     - full CRUD
     - full CRUD
     - read-only
     - apps, components
   * - cyclic-subscriptions
     - \-
     - yes
     - yes
     - yes
     - apps, components
   * - scripts
     - \-
     - yes
     - yes
     - \-
     - apps, components
   * - locks
     - \-
     - yes
     - yes
     - \-
     - apps, components
   * - triggers
     - yes (x-medkit)
     - yes
     - yes
     - yes (x-medkit)
     - apps, components
   * - fault-triggers
     - \-
     - \-
     - yes (x-medkit)
     - \-
     - not in SOVD

Every row can be absent on a given gateway. A resource the gateway does not
serve - turned off with ``<resource>.enabled``, or a feature that is not running
(no lock manager, no scripts backend, no fault-trigger engine, no trigger
manager) - is not supported: its routes answer ``404``
``x-medkit-resource-not-supported``, and the ``capabilities`` entry, the URI
field and the ``/docs`` sub-document all leave it out. The three surfaces are
built from one list, so they agree. See :ref:`Resources <config-resources>`.

Other extensions beyond SOVD:

- Vendor extension fields using ``x-medkit`` prefix (per SOVD extension mechanism)
- ``DELETE /faults`` - Clear all faults globally
- ``GET /faults/stream`` - SSE real-time fault notifications. Each event payload carries an
  optional ``x-medkit`` SOVD payload-extension object with ``entity_type`` and ``entity_id``
  fields naming the entity whose fault scope holds the record's first reporting source: the app,
  or else the external component. With nested node paths the app owning the longest source is named, and a
  tie goes to the smallest id. Consumers can hit
  ``/{entity_type}/{entity_id}/bulk-data/rosbags/{fault_code}`` directly without enumerating
  entities - that address serves the fault's newest recording. To reach an older one, list
  ``/bulk-data/rosbags`` and use the descriptor ``id``. When the named entity holds several
  records of the code, for example records owned by two paths below one app's node, that address
  serves the newest recording among them. Resolution is snapshotted at event
  arrival, so an event replayed from the buffer after discovery removed that entity still names
  it. The entire ``x-medkit`` object is omitted when no entity owns the record. Each gateway run starts
  numbering events at a random id, so a run does not know an id from an earlier one. When
  the stream cannot resume from ``Last-Event-ID`` (the id was not issued by this run, or the
  events after it were evicted), the first frame is a ``stream_reset`` event with an empty
  ``fault`` and a ``reason`` (``id_unknown`` or ``events_evicted``): events were lost, so
  re-read ``GET /faults``. What is still buffered after the loss is replayed after it. A
  connected client that reads too slowly for the 100-event buffer gets the same frame
  mid-stream, with the ``reason`` ``events_evicted`` and the number of events it lost in
  ``dropped``; the events still buffered for it follow. A stream opened without
  ``Last-Event-ID`` starts with an id-only block, so a client that
  then gets only keepalives still has a cursor to reconnect with.
  Breaking changes: event ids are no longer 1, 2, 3 from each start: each run starts at a random id in [1, 2^52], so an id is not comparable with one from an earlier run; a ``Last-Event-ID`` above the newest id issued, which the stream used to treat as caught up, now gets ``stream_reset``; ``stream_reset`` is a new event type whose ``fault`` is empty; and a stream opened without ``Last-Event-ID`` starts with an id-only block (``id: <n>`` and a blank line), which fires no event in an ``EventSource``.
- ``/health`` - Health check with discovery pipeline diagnostics
- ``/version-info`` - Gateway version information
- ``/docs`` - OpenAPI capability description
- SSE fault streaming - Real-time fault notifications
- ``x-medkit`` extension fields in responses

**Cross-Gateway Resource Aggregation:**

When aggregation is enabled, per-entity resource collection endpoints perform
real-time fan-out to peer gateways. The affected endpoints are: data,
operations, faults, configurations, logs, and the global ``GET /api/v1/faults``
endpoint. ``GET /api/v1/faults/stream`` also reaches every healthy peer, but it
is not an ``items`` merge: it holds one connection open per peer for as long as
a client is attached. See the fault-streaming section below. The gateway sends the same request to all healthy peers, merges their
``items`` arrays into the local response, and returns the combined result.
A peer whose last health check failed is not asked: the answer names it as a
failed peer with reason ``unreachable``.

If some peer requests fail during fan-out (peer unreachable or non-2xx
response), the response includes vendor metadata indicating partial results:

.. code-block:: json

   {
     "items": [],
     "x-medkit": {
       "partial": true,
       "failed_peers": ["secondary_gateway"],
       "peer_failures": [{"peer": "secondary_gateway", "reason": "timeout"}]
     }
   }

``failed_peers`` names which peers contributed nothing. ``peer_failures`` says
why, one entry per name, with ``reason`` one of:

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - ``reason``
     - Meaning
   * - ``timeout``
     - A budget ran out. Which one is named in the message: the connect budget
       means the peer never accepted the connection, a read or write budget
       means it did and the gateway stopped waiting, and
       ``aggregation.request_deadline_ms`` means the peer kept answering but
       had not finished when the request's deadline came.
   * - ``unreachable``
     - No usable answer arrived: connection refused, no route, TLS or redirect
       failure, or the peer died while the answer was arriving. Also a peer
       whose last health check failed, which the gateway did not ask.
   * - ``canceled``
     - This gateway stopped the call, which happens during its own shutdown.
   * - ``error-status``
     - The peer answered with a status outside 2xx.
   * - ``too-large``
     - The peer's body passed the peer-response size limit.
   * - ``invalid-response``
     - The peer answered with something that is not the JSON the route
       promises, including a body that nests arrays and objects more than 64
       levels deep or holds more than 1,000,000 values (array elements and
       object members, counted at every level). Such a body is refused before
       it is parsed.
   * - ``too-deep``
     - Global ``GET /faults`` only. The request had already passed through 16
       gateways, so this gateway did not ask the peer.

A peer that answers ``404`` with error code ``entity-not-found`` holds nothing
by the id in the path. A peer that answers ``404`` with vendor code
``x-medkit-resource-not-supported`` has the resource turned off (for example
``faults.enabled: false`` on ``GET /faults``) and holds none of it. Neither
contributes items, and neither is a failed peer: it does not mark the answer
partial and does not appear in ``failed_peers``.

On the global ``GET /faults`` a peer that could not reach one of its own
peers is reported partial in turn. The entry names both hops,
``<peer>/<its peer>``, with the reason the peer gave. One peer's answer adds
each name once and at most 1024 of them, and no more than 64 KiB of names and
reasons. A name longer than 1024 bytes is not listed, and a reason longer than
64 bytes reads ``unreachable``. A peer that names more still makes the answer
partial; the names past the bound are not listed.

Without ``peer_failures`` a client cannot tell a busy subsystem from a dead
one, which is the whole of what a partial answer is asked.

When all peers respond successfully, these fields are omitted. See the
:doc:`aggregation configuration guide </config/aggregation>` for setup details.

**A forwarded request that runs out of time, or whose answer is refused.**
``GET``, ``POST``, ``PUT``, ``DELETE`` and ``PATCH`` on a resource a peer owns
are proxied to that peer. The answers that come from this gateway rather than
from the peer:

.. list-table::
   :header-rows: 1
   :widths: 12 30 58

   * - Status
     - ``error_code``
     - When
   * - ``504``
     - ``not-responding``
     - A budget ran out before the peer answered. The message names which one
       and its value, because the connect, read and write budgets are three
       different keys and only one of them was the problem. The request may
       still be running on the peer.
   * - ``502``
     - ``vendor-error`` / ``x-medkit-peer-unavailable``
     - Nothing answered - refused, no route, or the peer died mid-answer.
   * - ``502``
     - ``vendor-error`` / ``x-medkit-peer-unavailable``
     - The peer's answer was longer than the 10 MB a peer is read for, and was
       not read.
   * - ``502``
     - ``vendor-error`` / ``x-medkit-peer-invalid-response``
     - The peer answered and the answer is refused: a detail describing
       another entity than the one asked for, a discovery response nested past
       64 levels or holding more than 1,000,000 values, or an answer that would
       grow by more than 10 MB when named by the IDs this gateway serves. A
       retry gets the same answer.
   * - ``508``
     - ``vendor-error`` / ``x-medkit-peer-loop``
     - The request came back to a gateway it had already passed through,
       would go to one, or passed through 16 gateways: the gateways aggregate
       each other. It is not forwarded again. A retry gets the same answer.

**A local operation that runs out of time.** ``POST
/{entity}/operations/{op}/executions`` answers ``504`` ``not-responding`` when
the backing ROS 2 service or action did not answer inside
``service_call_timeout_sec``, with a message naming the endpoint and
the budget; ``503`` when the endpoint is not on the graph at all; and ``500``
for any other transport failure. Previously all three answered ``500`` with a
fixed ``"Service call failed"`` / ``"Action execution failed"``, and a client
had to match on the text in ``parameters.details`` to learn it was a timeout.

**Fault streaming on an aggregating gateway.** ``GET /faults/stream`` on a
gateway with peers relays their streams into its own. Each relayed event
carries ``x-medkit.peer`` naming the gateway that raised the fault, and the
entity the peer attributed it to (``x-medkit.entity_type`` and ``entity_id``)
by the id it is served under here, or not at all when this gateway does not
serve it. The relay
is open only while a client is attached, because it holds one SSE client slot
on each peer and ``sse.max_clients`` defaults to 2. Replay via
``Last-Event-ID`` covers this gateway's own ids: two peers number their events
independently, so a reconnecting client resumes from what the aggregator has
buffered rather than from each peer's own history. A ``stream_reset`` a peer
sends (it restarted, so the relay's cursor was unknown to it) is relayed like
its fault events, with ``x-medkit.peer``: that peer's events were lost, so
re-read ``GET /faults``. It is buffered, so it can arrive mid-stream or in a
later replay, and its ``reason`` describes the peer's stream. A request carrying
``X-Medkit-No-Fan-Out`` is served from the local graph only, which is what
stops a chain of aggregating gateways relaying one event round the loop.

Because those relayed connections count against the peer's own
``sse.max_clients``, ``GET /health`` now reports how much of that cap is in
use:

.. code-block:: json

   {
     "status": "healthy",
     "x-medkit-sse": {"connected_clients": 1, "max_clients": 2}
   }

Without it, an operator refused a stream with ``503`` on a gateway nobody
appears to be watching has nothing to look at. The object is omitted when the
gateway has no SSE client tracker.

``GET /{entity}/configurations`` applies the same honesty to its *local*
backing nodes. This only arises for entities backed by more than one ROS 2
node; a single-node entity has no partial state, since its one node either
answers or the whole request fails. When several backing nodes contribute and
some answer while others do not, the response stays ``200`` but flags itself
``partial`` and names the failed nodes: nodes that were down or unresponsive
(``503``-class) in ``unavailable_nodes``, any other per-node failure in
``failed_nodes``. The parameters of the nodes that *did* answer are still
returned - a partial list never discards them:

.. code-block:: json

   {
     "items": [
       {"id": "use_sim_time", "name": "use_sim_time", "type": "parameter"}
     ],
     "x-medkit": {
       "partial": true,
       "unavailable_nodes": ["/down_node"]
     }
   }

This matches ``GET /{entity}/configurations/{param}``, which returns ``503``
``x-medkit-ros2-node-unavailable`` for the same backing-node outage.

When every backing node responds, ``unavailable_nodes`` and ``failed_nodes`` are
omitted. Note that ``partial`` may still appear on its own from the peer
fan-out described above, without any local unavailable node.

When *no* backing node answers, the route fails rather than returning an empty
partial list: it surfaces the highest-severity per-node failure, so a
node-unavailability outage returns ``503`` while a purely internal failure -
for example every backing node reporting shutdown - returns ``500``. This route
could not return ``500`` before; clients that previously saw ``503`` for a
manager shutdown now see ``500``.

Capability Description (OpenAPI Docs)
--------------------------------------

The gateway provides self-describing OpenAPI 3.1.0 capability descriptions at any level
of the API hierarchy. Append ``/docs`` to any valid path to receive a context-scoped
OpenAPI spec describing the available operations at that level.

How much of that description is derived from the handlers rather than asserted
beside them - and, for each mechanism, what keeps the two from drifting apart -
is set out in :doc:`/design/ros2_medkit_gateway/openapi_derivation`.

Every scoped spec is a **projection of the root document**: the paths at or
below the requested path, with the ids the request named substituted into the
templates and the ``in: path`` parameters those substitutions answered removed.
For a projected path, what a scoped spec says about an operation is what the
root spec says about it - status codes, schemas, roles and all.

Which prefixes resolve at all is narrower than which paths the gateway serves.
``PathResolver`` recognises a fixed set of resource-collection keywords -
``data``, ``data-categories``, ``data-groups``, ``operations``, ``faults``,
``configurations``, ``logs``, ``bulk-data``, ``cyclic-subscriptions``,
``triggers``, ``updates``, ``hosts`` - and nothing else. ``locks``, ``status``,
``scripts`` and ``fault-triggers`` answer ``200`` on the collection and are
advertised as URI fields on the entity detail response, but
``<entity-path>/docs`` answers ``404`` for them. Read the root document for
those.

The concrete data and operation item paths described below are the one thing in
a scoped spec that is *built* from the entity cache rather than projected. What
they add is the path itself - one key per discovered topic, service and action,
which SOVD asks for and one ``/data/{data_id}`` registration cannot give - and
the ``x-sovd-*`` extensions that go with it.

.. warning::

   **They add no payload schema today, on any gateway.** All four sites that
   build a ``TopicData`` push an empty type
   (``thread_safe_entity_cache.cpp``), so a topic's ROS 2 type never reaches
   this builder in any discovery mode. That is structural, not a property of
   one fixture. The ``/data`` listing does resolve the type - it is under
   ``x-medkit.ros2.type`` and ``x-medkit.type_info`` on each item - by a path
   this projection does not use. Until that type is wired through, read the
   listing for a topic's shape and treat these paths as addresses rather than
   schemas.

Everything else a built item says is copied from the projected route it sits
beside, because the two are the *same route*: ``/apps/x/data/temperature`` is
served by the handler registered at ``/apps/{app_id}/data/{data_id}``. Four
things are copied - the declared ``security``, the responses, the
``x-medkit-lock-guarded`` marker, and the non-path parameters (in practice
``X-Client-Id``; the fan-out header is declared on collection *listing* routes,
which are never an item's sibling). Path parameters are not, because a concrete
path has no placeholder for them, and ``operationId`` is not, because it must
stay unique across the document.

So a built item declares the same ``401``/``403`` components the middleware
actually answers with, the same ``416``, and the whole lock contract together -
the ``409``, the marker and ``X-Client-Id``, which
:ref:`locking <locking-blocked-operations>` treats as one declaration. It
follows ``auth.require_auth_for`` and ``locking.enabled`` for the same reason:
the projection does, and this is a copy of it.

**Responses are copied too, including the 2xx.** The gateway envelopes every
read - ``GET .../data/{data_id}`` answers ``DataValue``, ``GET
.../operations/{operation_id}`` answers ``OperationDetail`` - so a body built
from the ROS 2 message or service-response type would be a second,
contradictory answer for one route rather than a more specific one. The request
body is copied on the same terms: a built ``PUT`` publishes its own envelope
only where the topic's type is known, and inherits ``$ref: DataWriteRequest``
otherwise, which today is always.

A built operation item carries a ``GET`` only. The gateway registers no
``POST`` at ``/{entity}/operations/{operation_id}`` - execution is
``POST /{entity}/operations/{operation_id}/executions``, which the projection
publishes beside it - so a ``POST`` on the concrete path answers ``404``. The
ROS service-response schema belongs to that execution result and is not
published anywhere today.

Both scopes work this way, and the generator has to know which it is in: a
scoped spec substitutes the ids it was given into the path **keys**, so at
``<entity>/data/docs`` the sibling is still ``/data/{data_id}`` while at
``<entity>/data/<topic>/docs`` it has already become ``/data/<topic>``. A built
item whose sibling is not found is discarded rather than published
un-inherited. Where a projection sits at that key - specific-resource scope -
the projection survives; where none does, the item is simply absent. That
second case is reachable: a nested path such as
``/areas/robot/components/robot-controller/data/temperature/docs`` projects
nothing, and answers with empty ``paths``.

``GET /api/v1/docs``
   Returns the full OpenAPI spec for the gateway root, including all server-level
   endpoints, entity collections, and global resources.

``GET /api/v1/{entity-collection}/docs``
   The subtree under the collection (e.g. ``/apps/docs``, ``/components/docs``):
   the listing, the entity detail template, and everything below it.

``GET /api/v1/{entity-type}/{entity-id}/docs``
   The subtree under one entity, with its id substituted - the detail endpoint
   and every resource route registered for that entity type. Templates deeper
   than the entity (``{data_id}``, ``{fault_code}``) stay templated and keep
   their parameters.

``GET /api/v1/{entity-type}/{entity-id}/{resource}/docs``
   The subtree under one resource collection. For ``data`` and ``operations``
   this also carries one concrete path per discovered topic / service / action,
   whose payload schema is generated from the ROS 2 type - the one thing a route
   registration cannot know, and the only part of any scoped spec that is not a
   projection.

Each scoped spec carries the ``components/schemas`` entries its own ``$ref``
chains reach, not the full DTO set the root spec ships.

**Features:**

- Specs include SOVD extensions: ``x-sovd-version`` on every spec, and
  ``x-sovd-data-category`` / ``x-sovd-name`` /
  ``x-sovd-cyclic-subscription-supported`` on the concrete data and operation
  item paths described above
- Each operation declares exactly one success status, derived from the handler's
  C++ return type. The few operations whose handler can genuinely answer with one
  of several success shapes (``POST .../operations/{operation_id}/executions``,
  ``DELETE .../faults/{fault_code}``,
  ``DELETE .../configurations``) carry ``x-medkit-alternates: true`` and list every
  alternative under its own status code. A generated client can therefore branch on
  status only where that marker is present.
- The concrete data and operation item paths in an entity-level or
  resource-level spec come from the runtime entity cache, so they change as the
  ROS 2 graph does
- Specs are cached per entity cache generation for performance. The cache holds
  each document serialized, not parsed, so what it costs in memory is close to
  what the document costs on the wire; it is bounded both by entry count and by
  total bytes, and is emptied whenever either bound is reached or the entity
  cache generation changes. A document larger than the whole byte budget is
  served but not cached. None of this is observable from a response: the two
  ``/docs`` routes answer ``application/json`` with the same 2-space-indented
  body whether it came from the cache or was just generated
- The two ``/docs`` routes are themselves in the root spec, as
  ``getCapabilityDescription`` (``/docs``) and ``getScopedCapabilityDescription``
  (``/{entity_path}/docs``). The second one's ``entity_path`` parameter spans
  several path segments - it is the whole prefix, e.g. ``apps/temp_sensor/data`` -
  so a generated client must send its slashes unescaped.
- Routes mounted by a loaded plugin are in the root spec too, provided the plugin
  exports ``describe_plugin_routes`` (see :doc:`/tutorials/plugin-system`). They
  carry ``x-medkit-plugin-served: true``, and the tag each one declares is added
  to the document's global tag list. A plugin route whose path lies under a
  scoped path appears in that scoped spec as well, for the same reason a
  registry route does - both are projected from the same merged set. Where a
  plugin describes a path the registry already holds, the registry's description
  is the one published. A plugin that does not export the symbol serves routes
  that appear nowhere in any spec.
- With ``auth.hide_inaccessible`` on, every role but ``admin`` gets a document
  cut to what it may use, its lists at their defaults or not: a scoped spec keeps exactly the
  operations the role may call on that entity and the paths that carry one, and the root spec keeps the
  operations the role can call on at least one address (plugin routes are
  ``admin``-only and left out). ``<path>/docs`` is readable whenever ``GET <path>``
  is. The ``security`` requirements and the ``components`` section are not
  changed. The cache key then carries the caller's role, so roles never share a
  document. See :ref:`role-view`.

**Configuration:**

- ``docs.enabled`` (bool, default: ``true``) - Set to ``false`` to disable
  the ``/docs`` endpoints. Returns 501 when disabled.

**Swagger UI (optional):**

When built with ``-DENABLE_SWAGGER_UI=ON``, the gateway serves an interactive
Swagger UI at ``/api/v1/swagger-ui`` with embedded assets (no CDN dependency).

**Error Responses:**

- **404:** No capability description available for the requested path
- **501:** Capability description is disabled (``docs.enabled=false``)

See Also
~~~~~~~~

- :doc:`/config/discovery-options` for merge pipeline configuration
- :doc:`/tutorials/authentication` - Configure authentication
- :doc:`/config/server` - Server configuration options
