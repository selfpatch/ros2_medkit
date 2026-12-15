^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_gateway
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-15)
------------------
* **Breaking:** Authentication settings come from the environment, and secrets are no longer readable over ROS. ``MEDKIT_JWT_SECRET`` turns authentication on (an empty value, or this variable with ``auth.jwt_algorithm: RS256``, stops the start), ``MEDKIT_CLIENTS`` sets the clients as ``id:secret:role`` entries separated by commas, and ``MEDKIT_AUTH_DISABLED=1`` turns authentication off. ``ros2 param get`` shows a placeholder for the JWT secret, the client secrets and ``aggregation.peer_auth_header``, and ``none`` for ``auth.require_auth_for`` when authentication is off. ``plugins.<name>.*`` keys other than ``path`` are not declared as parameters, and the plugin still gets them. ``ros2 param set`` on ``auth.*`` and ``aggregation.peer_auth_header`` is refused. **Upgrade:** set the secrets in the environment, and do not reuse a ``ros2 param dump`` as a params file: a client secret equal to a placeholder stops the start. If the environment already sets one of the three variables, the gateway's authentication changes (`#641 <https://github.com/selfpatch/ros2_medkit/pull/641>`_)
* **Breaking:** Without authentication the gateway serves only the local machine. A ``server.host`` other than a loopback address stops the start with exit code 1, also for ``docker run <image>`` with no environment. **Upgrade:** turn authentication on, bind a loopback address, or set ``server.allow_unauthenticated_remote: true`` (launch argument ``allow_unauthenticated_remote:=true``) or ``MEDKIT_AUTH_DISABLED=1``. A failed bind (port in use, unknown address) ends the start with exit code 1, and two gateways can no longer serve the same address and port. The gateway waits up to ``server.bind_wait_sec`` (new, default ``70``, range 0-300) for the closing connections of an earlier process. ``gateway.launch.py``, ``gateway_https.launch.py`` and ``bringup.launch.py`` end when the gateway exits, with its exit code (`#808 <https://github.com/selfpatch/ros2_medkit/pull/808>`_)
* ``server.port`` accepts ``0``: the kernel picks a free port, and the gateway names it in its ``ready on`` log line (`#834 <https://github.com/selfpatch/ros2_medkit/pull/834>`_)
* **Breaking:** Tokens and refresh tokens. The gateway takes a client's role from its own client table, and a ``role`` claim in a token from another gateway is ignored. ``auth.max_refresh_tokens_per_client`` (new, default ``100``) limits the refresh tokens kept per client: a login at the limit drops the client's oldest live token, and when revoked tokens fill the limit the login answers ``429`` with ``Retry-After``. ``POST /auth/revoke`` also accepts a refresh token of another gateway that shares the signing key, keeps its revocations in a pool of the same size, and answers ``503`` with ``Retry-After`` when that pool is full. An open SSE stream or download ends when its token is revoked or expires. A token that is not in canonical JWS compact form is refused. New RS256 key files take effect after a restart. The ``Bearer`` scheme name is matched case-insensitively (`#809 <https://github.com/selfpatch/ros2_medkit/pull/809>`_, `#812 <https://github.com/selfpatch/ros2_medkit/pull/812>`_)
* **Breaking:** ``POST /auth/token`` (refresh) and ``POST /auth/revoke`` need the client's credentials, as HTTP Basic or as ``client_id`` and ``client_secret`` in the body, and a refresh token works only for the client it was issued to. Answers follow RFC 6749 and RFC 7009: a failed client authentication answers ``401 invalid_client`` with ``WWW-Authenticate: Basic`` (also ``POST /auth/authorize`` without credentials, which answered ``400``), an unknown, expired or revoked refresh token answers ``400 invalid_grant`` (was ``401``), and revoking an access token answers ``400 unsupported_token_type`` (was ``200``). ``POST /auth/revoke`` accepts form encoding and JSON, a repeated form parameter or another content type answers ``400 invalid_request``, and the three endpoints send ``Cache-Control: no-store``. An error the HTTP layer answers before a handler (for example ``413`` or ``414``) has an error code that matches its status. **Upgrade:** send the client credentials on refresh and revoke (`#810 <https://github.com/selfpatch/ros2_medkit/pull/810>`_)
* ``auth.public_routes`` (new, default empty) lists routes a caller reaches without a token on a gateway that requires authentication. Each entry is ``METHOD /path`` and matches one route exactly, and an entry that does not parse stops the start. When ``GET /api/v1/health`` is listed, a caller without a valid token gets only ``status``, ``timestamp``, ``warning_schema_version``, an empty ``warnings`` and ``x-medkit-reduced: true``, so a liveness probe can check a closed gateway. An aggregator that gets this reduced body from a peer reads the peer's four discovery collections, and a ``401`` or ``403`` on one of them marks the peer offline (`#812 <https://github.com/selfpatch/ros2_medkit/pull/812>`_)
* **Breaking:** Rate limiting meters every request except a CORS preflight (an ``OPTIONS`` with ``Access-Control-Request-Method``), ``OPTIONS`` included, and a plain ``OPTIONS`` goes to its route (for example ``401`` or ``404``, was ``204`` or ``403``). On a route that needs authentication, a request without ``Authorization`` gets ``401`` and no rate-limit headers, and a request over the limit with an ``Authorization`` header gets ``429`` without ``Retry-After`` and ``X-RateLimit-*``, valid token or not. ``X-RateLimit-*`` and the full ``429`` go only to callers that passed authentication, and to every caller on a route that needs none (`#811 <https://github.com/selfpatch/ros2_medkit/pull/811>`_)
* **Breaking:** ``server.tls.min_version`` is the real protocol floor of the HTTPS server, and with TLS on a value other than ``1.2`` or ``1.3`` stops the start. A client limited to TLS 1.2 is refused with ``1.3``. ``server.tls.require_client_cert`` (new, default ``false``) turns on mutual TLS: the server requires a client certificate signed by a CA in ``server.tls.ca_file``, and does not start when ``ca_file`` holds no CA or TLS is off. A client certificate does not replace a token. ``server.tls.*`` is read at start, and ``ros2 param set`` on it is refused. With ``auth.require_auth_for`` ``write`` or ``all``, a non-loopback ``server.host`` and TLS off, the gateway warns that secrets travel in clear text. ``gateway_https.launch.py`` turns mutual TLS on from ``require_client_cert:=true`` or from ``config_file``, and makes a client certificate with its dev CA (`#813 <https://github.com/selfpatch/ros2_medkit/pull/813>`_)
* **Breaking:** In ``rate_limiting.endpoint_limits`` a ``*`` matches one path segment, so ``/api/v1/*/operations/*`` matched no route. The secure profile ``gateway_params.secure.yaml`` now limits starting and listing operation executions (``/api/v1/*/*/operations/*/executions``) to 30 requests per minute per client, in a bucket of its own. The profile lists ``auth.public_routes``, and ``scripts/generate_dev_certs.sh`` also writes ``client.pem`` and ``client-key.pem``. **Upgrade:** check your own ``endpoint_limits`` patterns against the real routes (`#814 <https://github.com/selfpatch/ros2_medkit/pull/814>`_)
* **Breaking:** A resource the gateway does not serve is not supported, with one rule for all of them. Every route of it answers ``404`` with ``error_code: vendor-error``, ``vendor_code: x-medkit-resource-not-supported`` and the resource name in ``parameters.resource``. It is gone from every entity's capabilities and links, from the entity ``/docs`` and the root ``/docs``, and from the root ``endpoints``, and its root capability flag is ``false``. Triggers, fault triggers, locks, updates and scripts answered ``501`` for this before, and some stayed in the capabilities or in ``/docs``. **Upgrade:** clients that tested for ``501`` test for this ``404`` (`#917 <https://github.com/selfpatch/ros2_medkit/pull/917>`_)
* Every resource has a switch, default ``true``: ``data.enabled``, ``operations.enabled``, ``configurations.enabled``, ``faults.enabled``, ``logs.enabled``, ``bulk_data.enabled``, ``cyclic_subscriptions.enabled``, ``scripts.enabled`` and ``status.enabled``. A resource that is switched off is not supported, as above. ``data.enabled`` covers ``data-categories`` and ``data-groups``, and ``faults.enabled`` covers ``GET`` and ``DELETE /faults`` and ``/faults/stream``. Creating a cyclic subscription or a trigger on a resource that is not supported answers ``501 not-implemented``. A persistent trigger on it is not restored at start and stays in the store, so it returns when the resource is on again. Fault details leave out rosbag snapshots while ``bulk_data.enabled`` is false (`#918 <https://github.com/selfpatch/ros2_medkit/pull/918>`_)
* **Breaking:** A write that does not fit its type answers ``400 invalid-parameter`` and publishes or sends nothing. ``PUT .../data/{topic}`` and the ``parameters`` of a service or action execution are checked against the type before anything is converted, and ``parameters.fields`` lists each field with its message (at most 20). Before, a misspelt field answered ``200`` and set nothing, a value outside its type was cut or published whole, and an array of the wrong size answered ``500``. Strings and arrays are held to their bounds, integers to their range, and a fixed array of messages with too many elements no longer writes past the array. A sequence with a default is replaced by the written items, not appended to. ``"parameters": []`` is refused. An execution's ``parameters`` can be left out or ``null`` when every field has its default. Reads follow the type of each field, and empty arrays read as ``[]`` (`#891 <https://github.com/selfpatch/ros2_medkit/pull/891>`_)
* **Breaking:** A parameter write reads the parameter's descriptor first. A dynamically typed parameter gets the JSON value's own type, so ``1.5`` for an integer field is rejected instead of cut to ``1``. A JSON ``null`` answers ``400`` on every parameter. A rejection answers ``403`` only when the descriptor says read-only, where a reason that contained the text ``read-only`` answered ``403`` before (`#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_)
* **Breaking:** A peer entity whose id is already used here is served as ``<peer>__<id>``, so an id means one entity and a request for one entity no longer reaches another of another type. A peer entity that cannot get a valid id is dropped with a warning, with all references to it. When two peers declare one id, the peer that comes first in the peer list keeps the bare id, also while that peer is unreachable. A request and its fan-out go only to the peers that gave the entity, and nested peer routes (``/areas/{a}/subareas/{b}/...``) are sent with both ids translated. **Upgrade:** where another peer held a colliding id before, that peer's entity is now ``<peer>__<id>``; see ``docs/config/aggregation.rst`` (`#771 <https://github.com/selfpatch/ros2_medkit/pull/771>`_)
* Responses forwarded from a peer name entities by the ids this gateway serves. Details, links, relationship items and the ``Location`` of a forwarded ``201`` or ``202`` use served ids, and absolute peer links become paths on this gateway. A forwarded detail of another entity is refused with ``502 vendor-error``, and references to entities the peer did not declare are removed. A peer answer that cannot be used is refused with ``502`` and ``vendor_code`` ``x-medkit-peer-invalid-response``. A peer's bare configuration item is qualified with the owner the peer names, and an item that cannot be placed is listed in ``peer_dropped_items``. The resource of a forwarded trigger or cyclic subscription is sent in the peer's id (`#828 <https://github.com/selfpatch/ros2_medkit/pull/828>`_)
* Status, cancel and stop of an execution on a peer entity reach the peer that ran it, and a goal answers only under the entity and operation that started it, also after the action server is gone. Through an Area or Function a bare operation id works like a qualified one. A bare id that two members carry is refused with ``400 invalid-request`` naming the qualified ids, and when a peer cannot be asked the start answers ``504 not-responding``. ``X-Medkit-No-Fan-Out`` stops that lookup. A service and an action at one ROS path start their own operations (`#829 <https://github.com/selfpatch/ros2_medkit/pull/829>`_)
* A peer that stops answering no longer removes the Areas it declared. What it declared stays with ``x-medkit.available: false``, what it found at runtime is removed, and the gateway sends nothing to it. Details come from the declaration, collections answer ``504 not-responding``, status answers ``notReady``, and a fan-out lists each peer it did not ask in ``failed_peers`` with reason ``unreachable`` and answers ``partial``. Areas carry ``x-medkit.source``, and a forwarded discovery response carries this gateway's ``x-medkit.source`` and ``x-medkit.contributors``. A discovered peer that stays unhealthy past ``aggregation.discovered_peer_expiry_ms`` (new, default ``240000``, range 1000-86400000) is removed with its declaration, and when it announces itself again it gets back its place in the peer order and its bare ids. ``aggregation.max_discovered_peer_slots`` (new, default ``1000``, up to ``100000``) bounds how many discovered peer names keep their place (`#831 <https://github.com/selfpatch/ros2_medkit/pull/831>`_)
* A peer can no longer crash the gateway or block it. A peer answer stops at 10 MB, JSON deeper than 64 levels or with more than 1,000,000 values is refused before parsing, and one refresh keeps at most 250,000 records and 16 MiB of text from one peer, above which the gateway keeps the peer's last complete data. Every peer request has a deadline, ``aggregation.request_deadline_ms`` (new, default ``30000``, range 100-600000), and reading one peer's entities has one: ``aggregation.fetch_deadline_ms`` (new, default ``10000``) plus ``aggregation.fetch_deadline_per_entity_ms`` (new, default ``5``, range 0-1000) for each entity the peer lists. A failed peer ``/health`` is asked once more before the peer is marked unhealthy. Shutdown cancels all peer calls in flight, and peers are read after the start, so a slow peer does not delay it (`#827 <https://github.com/selfpatch/ros2_medkit/pull/827>`_)
* Gateways that aggregate each other (a cycle) are a configuration error, and the gateway refuses a forwarded request that comes back round one. Every forward carries ``X-Medkit-Fan-Out-Visited``, and a gateway that finds its own id there, the id of the peer it would send to, or 16 ids answers ``508`` with ``vendor_code`` ``x-medkit-peer-loop``. A refresh that gets this ``508`` for an entity keeps the entity without its resources and merges the rest of the peer. One gateway discovers and the others announce, so mDNS examples no longer set both on every gateway (`#903 <https://github.com/selfpatch/ros2_medkit/pull/903>`_)
* **Breaking (C++ API):** ``PLUGIN_API_VERSION`` goes from 7 to 8, so every plugin must be rebuilt. An entity is named by its type and id, because ids are unique per type only and an Area and an App can share an id. Locks, cyclic subscriptions, samplers, triggers, members, plugin entity ownership and resource routes use type and id, so a lock on Component ``x`` no longer shows on App ``x``. ``ResourceChange`` and ``NotifierFilter`` carry ``entity_type``, ``ResourceChangeNotifier::notify()`` takes it before the entity id, and the callback of ``register_sampler`` gets the ``SovdEntityType`` as its first argument. ``PluginContext`` has typed ``get_entity``, ``list_entity_faults``, ``register_entity_capability``, ``get_entity_capabilities``, ``check_lock``, ``acquire_lock`` and ``release_lock``, and ``entity_types_of(id)``. ``PluginManager::register_entity_ownership`` takes a ``MemberRef``. ``Area`` and ``Function`` get ``available``. **Upgrade:** rebuild plugins against 0.8.0 and move to the typed calls (`#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_, `#831 <https://github.com/selfpatch/ros2_medkit/pull/831>`_)
* **Breaking (C++ API):** The id-only ``PluginContext`` calls are ``[[deprecated]]``. They still compile, but resolve a bare id only when exactly one entity holds it. An id that more than one entity holds is refused with one warning naming the id and the types: ``get_entity`` returns ``nullopt``, ``list_entity_faults`` returns an error object, ``get_entity_capabilities`` returns an empty list, and the lock calls fail or deny. No lock is taken on an id that no entity holds. A plugin built with ``-Werror`` and deprecation warnings must move to the typed calls (`#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_)
* **Breaking (C++ API):** The lookups that name an entity by id alone are removed from the gateway core: ``ThreadSafeEntityCache::find_entity``, ``get_entity_type`` and the id-only ``get_entity_data`` and ``get_entity_configurations``, ``AggregationService::get_operations_by_id``, and ``AggregationManager::find_peer_for_entity`` with ``update_routing_table``. Use the typed calls and ``has_entity(type, id)`` (`#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_)
* A lock on any entity that holds an id meets the lock requirement of ``bulk-data``, logs and faults, which the entities of one id share, and the server-wide ``DELETE /faults`` checks the same locks. A lock on an entity that left discovery keeps guarding these resources until it expires, and its owner lists, extends and releases it through the lock routes of the entity with the same id. A fault under an id that several types hold fires each trigger once (`#830 <https://github.com/selfpatch/ros2_medkit/pull/830>`_)
* **Breaking (C++ API):** ``EntityDiscovery::get_refresh_status()`` is a new pure virtual method. Out-of-tree hosts that implement ``EntityDiscovery`` must add it. ``GET /health`` has ``discovery.refresh`` with ``passes`` (completed refresh passes since start, counted also when a pass throws) and ``pending`` (a graph change waits for its pass, or the pass runs), so a client can wait for the entity cache to settle after a graph change. A reduced ``/health`` has no ``discovery.refresh`` (`#936 <https://github.com/selfpatch/ros2_medkit/pull/936>`_)
* A plugin entity's freeze frame survives a gateway restart. The frames go to a SQLite store at ``entity_freeze_frame.storage.path``. When that is empty and ``triggers.storage.path`` is set, they go to ``entity_freeze_frames.db`` in the same directory, and with ``triggers.storage.path: ":memory:"`` they stay in memory. At start the gateway asks the fault manager for every fault and serves a reloaded frame only for the same occurrence, with its original ``captured_at``. A frame of another occurrence, or of a fault the fault manager no longer holds, is dropped. Until the fault manager answers (retried every 5 s), reloaded frames are hidden. For a fault of a plugin-backed component with no frame of its own, such as ``PLC_COMMS_LOST``, the capture keeps one frame per hosted app that has values, named after the app (`#680 <https://github.com/selfpatch/ros2_medkit/pull/680>`_, `#681 <https://github.com/selfpatch/ros2_medkit/pull/681>`_)
* ``GET /{entity}/bulk-data/rosbags`` gives each recording ``x-medkit.priority`` (the highest retention priority of its faults, ``0`` without valid retention rules) and ``x-medkit.deletable``. The App of the fault manager (and an entity that hosts it) lists and downloads every recording. A recording downloads under an entity when the entity's list shows it or the entity's fault route shows one of its faults, so a recording of a fault that two apps report downloads under both. A recording that cannot be read is left out of ``items`` and listed in ``x-medkit.errors`` with vendor code ``x-medkit-recording-unavailable``, and its manifest and files answer ``503``. **Upgrade:** the gateway and the fault manager must come from the same release, because ``ListRosbags.srv`` changed (`#857 <https://github.com/selfpatch/ros2_medkit/pull/857>`_, `#862 <https://github.com/selfpatch/ros2_medkit/pull/862>`_)
* ``DELETE /api/v1/{apps|components}/{id}/bulk-data/rosbags/{recording_id}`` deletes a whole recording and answers ``204`` when every linked fault is ``CLEARED`` or ``HEALED``. It answers ``409`` with the fault codes in ``parameters.fault_codes`` when a linked fault is still active, ``404`` for an id that is not a recording or is outside the entity's scope (``vendor_code`` ``x-medkit-recording-not-found`` when the fault manager holds no such recording), and ``503`` when the fault manager cannot answer or the recording cannot be looked up now. The route needs the ``OPERATOR`` role and the entity's lock. With the audit log on, a delete appends one ``rosbag_deleted`` event per linked fault. The route answered ``400`` before (`#865 <https://github.com/selfpatch/ros2_medkit/pull/865>`_)
* Rosbag retention parameters of the fault manager can be changed while it runs, through ``PUT .../configurations/...`` on its App. A bad value answers ``400`` with the reason, and a key that was not given at start is not declared (``400``): adding a rule needs a restart (`#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_)
* ``gateway.launch.py`` adds ``graph_provider`` to the plugins that the params files list, once. Before, with ``ros2_medkit_graph_provider`` installed, it dropped every plugin that a ``config_file`` listed. A ``plugins.graph_provider.path`` in a file wins over the path the launch finds. ``bringup.launch.py`` has a new argument ``gateway_config_file``, passed to ``gateway.launch.py`` as its ``config_file``, which defaults to ``config_file`` when that is given (`#848 <https://github.com/selfpatch/ros2_medkit/pull/848>`_)
* ``GET /faults/stream`` checks an idle client's socket every 250 ms and frees the slot of a disconnected client, also on an idle TLS stream. Before, a disconnected idle client held its slot until the keepalive interval ended, 30 s by default (`#931 <https://github.com/selfpatch/ros2_medkit/pull/931>`_)
* An OpenAPI request that is in flight when discovery changes the graph no longer fills the document cache with a stale document, and a scoped document is built from one snapshot of the entity cache (`#927 <https://github.com/selfpatch/ros2_medkit/pull/927>`_, `#930 <https://github.com/selfpatch/ros2_medkit/pull/930>`_)
* A plugin that mounts custom HTTP routes without exporting ``describe_plugin_routes`` gets a warning at start naming the plugin and the number of its routes (`#933 <https://github.com/selfpatch/ros2_medkit/pull/933>`_)
* ``triggers.topic_retry_interval_ms`` (new, default ``5000``, range 100-60000) sets the period of the retry that subscribes a data trigger whose topic cannot be resolved yet, and ``triggers.topic_resolve_timeout_sec`` (new, default ``60``, range 1-3600) sets how long it keeps trying. A value outside the range is clamped with a warning. A failed subscription is logged at most once per topic per 5 s (`#938 <https://github.com/selfpatch/ros2_medkit/pull/938>`_)
* Hybrid discovery leaves the gateway's own nodes and the parameter client nodes of ``graph_watchdog`` and ``param_beacon`` out of the orphan report. An id that two entity types share is logged once at INFO. A manifest that gives two entity types one id fails to load, and the message names both types (``ID 'x' is used by both Area and Function``) (`#832 <https://github.com/selfpatch/ros2_medkit/pull/832>`_)
* The gateway builds on macOS (the shutdown signal thread uses a pipe and ``pselect`` where ``eventfd`` is missing, and plugin modules link there) and on RHEL 8 with GCC 8 and glibc 2.28. A cpp-httplib older than 0.14 falls back to the vendored copy (`#815 <https://github.com/selfpatch/ros2_medkit/pull/815>`_, `#878 <https://github.com/selfpatch/ros2_medkit/pull/878>`_, `#893 <https://github.com/selfpatch/ros2_medkit/pull/893>`_)
* Contributors: @ahmedsleem109, @bburda, @foreverbeing, @idesign0, @mfaferek93

0.7.2 (2026-11-19)
------------------
* The bringup preset (``config/bringup_params.yaml``) sets ``snapshots.rosbag.topics`` to ``all``. With the parameter default ``entity`` a fault from the diagnostic_bridge was recorded with the bridge's own topics only, so a ``/diagnostics`` fault got a recording with ``/diagnostics`` and nothing about the robot. The parameter default stays ``entity``, and topics whose name contains ``/image``, ``/points``, ``/depth`` or ``/compressed`` stay out of the recording. A recording made with the preset is larger than before (`#804 <https://github.com/selfpatch/ros2_medkit/pull/804>`_)
* Contributors: @mfaferek93

0.7.1 (2026-11-18)
------------------
* A recording can be read by its manifest. The rosbag descriptors of ``GET /{entity}/bulk-data/rosbags`` say whether a recording has a manifest, the manifest names the recording's files, and each file is downloaded on its own route. Both download routes answer RFC 9110 range requests, and a manifest is served whole when the request carries a ``Range`` (`#785 <https://github.com/selfpatch/ros2_medkit/pull/785>`_)
* **Breaking:** ``GET /{entity}/bulk-data/rosbags`` answers ``503`` when the fault manager cannot list one of the sources. 0.7.0 answered ``200`` with a short or empty list (`#785 <https://github.com/selfpatch/ros2_medkit/pull/785>`_)
* A recording's ``size`` is the sum of the storage files its metadata names. For a split recording the download route serves only the first storage file, so ``size`` is larger than that download's ``Content-Length``; the listing descriptor gives the file count as ``x-medkit.storage_files``, and the download answers ``500`` when the first named file is missing. An unreadable bag no longer fails the listing, and a storage file that is a symlink is neither sized nor served (`#679 <https://github.com/selfpatch/ros2_medkit/pull/679>`_, `#684 <https://github.com/selfpatch/ros2_medkit/pull/684>`_, `#785 <https://github.com/selfpatch/ros2_medkit/pull/785>`_)
* The gateway's own helper nodes are no longer listed as apps or reported as undeclared nodes, also for a namespaced gateway, and a graph leftover is hidden for a node discovery saw running. 0.7.0 hid no graph leftovers (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_). The helper nodes run on the gateway node's context under their own hidden names (`#723 <https://github.com/selfpatch/ros2_medkit/pull/723>`_, `#725 <https://github.com/selfpatch/ros2_medkit/pull/725>`_)
* ``GET /faults`` on a chain of aggregating gateways lists the chain's faults without looping. A request carries the path it has visited in ``X-Medkit-Fan-Out-Visited``, and a gateway that receives it asks only the peers that are not on the path yet. A path that is too long is reported as a ``too-deep`` peer failure, and ``GET /health`` has a new ``x-medkit-instance-id``. **Upgrade all gateways of a chain together:** a 0.7.0 aggregator sends only ``X-Medkit-No-Fan-Out``, which a 0.7.1 gateway answers with its own faults, so in a chain A (0.7.0) -> B (0.7.1) -> C, A stops listing the faults of C and the answer is not marked partial (`#721 <https://github.com/selfpatch/ros2_medkit/pull/721>`_)
* Peer discovery browses mDNS from port 5353, bound to the mDNS group, so peers answer by multicast (`#720 <https://github.com/selfpatch/ros2_medkit/pull/720>`_)
* Triggers: the resource path is percent-decoded the way a ``GET`` path is, topic resolution accepts an encoded leading slash, a polled data trigger sees the value the way a topic trigger does, and unsubscribing a notifier ends delivery before the call returns
* Cyclic subscriptions read their items the way ``GET`` reads them, and their resource path is decoded like a ``GET`` path
* Shutdown: ``SIGINT`` and ``SIGTERM`` are taken on one dedicated thread (`#757 <https://github.com/selfpatch/ros2_medkit/pull/757>`_), and a signal that arrives during startup is deferred until startup is done (`#734 <https://github.com/selfpatch/ros2_medkit/pull/734>`_). For plugin authors: both signals stay blocked in every other thread, and a child process keeps that mask across fork and exec. A process a plugin starts keeps ``SIGTERM`` pending until it unblocks it, so a stop that sends ``SIGTERM`` does not end ``sleep`` or a Python script. The built-in script provider resets the mask for this reason
* Services of a restarted node are read from its reply writers (`#733 <https://github.com/selfpatch/ros2_medkit/pull/733>`_), and only served entities are listed as Function hosts (`#726 <https://github.com/selfpatch/ros2_medkit/pull/726>`_)
* A script started without a payload gets ``/dev/null`` as stdin instead of inheriting the gateway's (`#752 <https://github.com/selfpatch/ros2_medkit/pull/752>`_)
* The bulk-data categories list only what the host serves, and a host without rosbags answers the rosbags category as an unknown category (`#760 <https://github.com/selfpatch/ros2_medkit/pull/760>`_)
* The REST configuration carries the server name, the vendor name and the version, and the API documentation page shows the configured server name
* A plugin entity's freeze frame says where its values came from (`#660 <https://github.com/selfpatch/ros2_medkit/pull/660>`_)
* **Breaking (C++ API):** ``DataAccessManager::get_type_introspection()`` is removed from ``data_access_manager.hpp``. Message, service and action schemas come through ``TypeSchemaProvider``, and code that calls the old method does not compile (`#750 <https://github.com/selfpatch/ros2_medkit/pull/750>`_)
* The HTTP layer, triggers, lock expiry, scripts, peer aggregation, freeze-frame capture, the cyclic-subscription samplers and the bulk-data store are built by a ROS-free gateway core, and one fault event source is shared between its consumers (`#746 <https://github.com/selfpatch/ros2_medkit/pull/746>`_, `#747 <https://github.com/selfpatch/ros2_medkit/pull/747>`_, `#748 <https://github.com/selfpatch/ros2_medkit/pull/748>`_, `#749 <https://github.com/selfpatch/ros2_medkit/pull/749>`_, `#751 <https://github.com/selfpatch/ros2_medkit/pull/751>`_, `#757 <https://github.com/selfpatch/ros2_medkit/pull/757>`_, `#758 <https://github.com/selfpatch/ros2_medkit/pull/758>`_, `#760 <https://github.com/selfpatch/ros2_medkit/pull/760>`_, `#761 <https://github.com/selfpatch/ros2_medkit/pull/761>`_, `#762 <https://github.com/selfpatch/ros2_medkit/pull/762>`_, `#763 <https://github.com/selfpatch/ros2_medkit/pull/763>`_, `#764 <https://github.com/selfpatch/ros2_medkit/pull/764>`_)
* Contributors: @bburda, @mfaferek93

0.7.0 (2026-08-27)
------------------
* Rosbag bulk-data is addressed by recording id instead of fault code, so a fault holding several recordings can expose each one. ``GET /{entity}/bulk-data/rosbags`` now emits one descriptor per recording rather than one per fault - a burst that shares a bag used to appear as several entries each reporting the full bag size - and the covered faults move into ``x-medkit.fault_codes`` (was the scalar ``x-medkit.fault_code``). Old URLs keep working: an id that is not a recording is resolved as a fault code and serves that fault's newest recording, which is what it returned before. Authorization is unchanged in effect - a download is allowed when any fault the recording covers is in the entity's source scope, which is exactly the set that could reach it previously (`#623 <https://github.com/selfpatch/ros2_medkit/pull/623>`_, `#620 <https://github.com/selfpatch/ros2_medkit/issues/620>`_)
* Manual asset inventory: a manifest ``assets:`` list and a new ``discovery.inventory.csv_path`` parameter declare assets that no protocol layer can describe (or fully describe). Both paths recognize the canonical names ``id, manufacturer, model, serial, hardware_rev, firmware, endpoint, role, area`` plus the shared aliases (``serial_number``, ``hardware_revision`` / ``hw_rev``, ``firmware_version`` / ``fw``) and keep any other column / key as an extra; RFC-4180-style quoting is honored. Each asset becomes a Component with ``source = "inventory"`` and a structured asset identity carrying per-field provenance, appended to the base manifest on every load / reload and merged into the tree by id alongside protocol-discovered structure; ``area`` places the asset under an Area, without it the asset appears only in the flat component list. CSV rows never fail the load: rows without an ``id`` are skipped with a warning, for duplicate ids the first row wins, a row whose id is already a manifest component keeps the manifest definition (the row's identity is folded in as gap-fill), and an unknown ``area`` is dropped with a warning. The CSV is size-capped at 1 MiB before being read; a missing file is skipped with a warning (mirrors ``fragments_dir``), while an unreadable or malformed one fails the load / reload. Requires a manifest-backed discovery mode (``manifest_only`` / ``hybrid`` with ``discovery.manifest_path`` set); empty = disabled (default) (`#493 <https://github.com/selfpatch/ros2_medkit/pull/493>`_, `#490 <https://github.com/selfpatch/ros2_medkit/issues/490>`_)
* **Breaking:** the lifecycle status ``operationId`` values were singularized - ``getAppStatus`` and ``putAppStatusRestart`` rather than the plural collection forms they were built from before - so a generated client gets renamed methods for those operations (`#497 <https://github.com/selfpatch/ros2_medkit/pull/497>`_)
* Aggregation now separates the time budget for reading metadata from the budget for real work. One ``aggregation.timeout_ms`` was applied as both the connect and the read timeout for every call, so a synchronous service call on a peer got two seconds end to end while the peer's own budget for the same call was ten; a large resource fanned out to a peer could not finish inside it either. The write timeout, which was never set and stayed at the cpp-httplib default, now follows the configured budget, and the timeout values are validated and reported rather than silently clamped (`#638 <https://github.com/selfpatch/ros2_medkit/pull/638>`_, `#528 <https://github.com/selfpatch/ros2_medkit/issues/528>`_)
* A request that ran out of time is reported as a timeout. A peer that did not answer in the budget returns ``504`` with ``ERR_NOT_RESPONDING`` instead of ``502`` claiming the peer is unavailable - which it did while that peer was answering the same request - a fanned-out collection carries the per-peer failure reason instead of only a boolean, and an operation that exceeds its own service-call budget says so rather than returning a generic failure (`#638 <https://github.com/selfpatch/ros2_medkit/pull/638>`_, `#612 <https://github.com/selfpatch/ros2_medkit/issues/612>`_)
* ``GET /faults/stream`` on an aggregating gateway relays its peers' fault events. It previously returned ``200`` with an open stream that only ever sent keepalive comments, which is indistinguishable from a healthy system - and on a deployment where the aggregator is the only reachable port, it was the only fault stream available (`#638 <https://github.com/selfpatch/ros2_medkit/pull/638>`_, `#611 <https://github.com/selfpatch/ros2_medkit/issues/611>`_)
* One addressing model for an aggregating entity's resources, so the aggregator no longer refuses or 404s work its peers can serve (`#626 <https://github.com/selfpatch/ros2_medkit/pull/626>`_, `#613 <https://github.com/selfpatch/ros2_medkit/issues/613>`_)
* Nested ``plugins.<name>.*`` parameters are rebuilt into a nested object instead of a flat dotted key, so nested plugin configuration reaches the plugin again (`#518 <https://github.com/selfpatch/ros2_medkit/pull/518>`_, `#520 <https://github.com/selfpatch/ros2_medkit/issues/520>`_)
* Discovery configuration is read from the documented top-level ``config:`` key. It was only ever read from ``discovery.config``, so the documented form was dropped without a word and unmanifested nodes leaked into the tree in hybrid mode (`#609 <https://github.com/selfpatch/ros2_medkit/pull/609>`_, `#529 <https://github.com/selfpatch/ros2_medkit/issues/529>`_)
* Every startup parameter that is coerced or refused is reported. A clamped thread count or keep-alive timeout used to change the value and log nothing, leaving the configuration file and the running process in silent disagreement. Integer parameters are read as the int64 a ROS parameter holds and validated before narrowing, so a value past ``INT_MAX`` can no longer wrap back into the legal band and pass its own range check, and range checks are written so that NaN is refused rather than accepted (`#607 <https://github.com/selfpatch/ros2_medkit/pull/607>`_, `#603 <https://github.com/selfpatch/ros2_medkit/issues/603>`_)
* ``server.executor_threads`` is real rather than advisory, and a cancel that runs out of time is reported as a timeout (`#593 <https://github.com/selfpatch/ros2_medkit/pull/593>`_)
* An unresponsive parameter node no longer hangs the REST API (`#532 <https://github.com/selfpatch/ros2_medkit/pull/532>`_), per-node parameter caches are bounded with LRU eviction (`#534 <https://github.com/selfpatch/ros2_medkit/pull/534>`_), the transport's node is released before the context dies (`#567 <https://github.com/selfpatch/ros2_medkit/pull/567>`_), and the parameter error surface is consistent between list and get, with a non-404 error winning over NOT_FOUND across nodes (`#540 <https://github.com/selfpatch/ros2_medkit/pull/540>`_, `#543 <https://github.com/selfpatch/ros2_medkit/pull/543>`_)
* Faults from plugin-provided entities are visible in the fault list, in fault detail and in freeze-frame through fault-scope ownership (`#503 <https://github.com/selfpatch/ros2_medkit/pull/503>`_), an external Component owns its fault-manager faults (`#530 <https://github.com/selfpatch/ros2_medkit/pull/530>`_), plugin-provided entities own their bulk data and logs (`#560 <https://github.com/selfpatch/ros2_medkit/pull/560>`_), and the external flag survives the hybrid merge (`#522 <https://github.com/selfpatch/ros2_medkit/pull/522>`_)
* Zero-config freeze-frame for plugin-backed entities: when a fault confirms with a plugin-owned reporting source, that entity's current data values are snapshotted with no configuration. Plugin entities report under their bare SOVD entity id and their values are not ROS topics, so the fault manager's own snapshot capture could never reach them. Gated on at least one plugin being loaded (`#538 <https://github.com/selfpatch/ros2_medkit/pull/538>`_), a fault already raised at gateway startup gets one (`#563 <https://github.com/selfpatch/ros2_medkit/pull/563>`_), and so does an entity serving last known values (`#565 <https://github.com/selfpatch/ros2_medkit/pull/565>`_)
* Data triggers work on plugin-provided entities, resolving from declared topics, and fail loudly on a topic name that cannot be resolved instead of silently never firing (`#592 <https://github.com/selfpatch/ros2_medkit/pull/592>`_). Trigger subscriptions go through the shared subscription executor (`#549 <https://github.com/selfpatch/ros2_medkit/pull/549>`_)
* Asset identity model with per-field provenance and merge-by-identity (`#488 <https://github.com/selfpatch/ros2_medkit/pull/488>`_)
* Build, image and test: an arm64 multi-arch image gated on tag or dispatch (`#508 <https://github.com/selfpatch/ros2_medkit/pull/508>`_), the fault bridges and ``ros2_medkit_fault_detection`` bundled into the image (`#470 <https://github.com/selfpatch/ros2_medkit/pull/470>`_, `#494 <https://github.com/selfpatch/ros2_medkit/pull/494>`_), coverage instrumentation for every C++ package (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_), and clang-tidy analysing a package's translation units in parallel, cutting PR feedback time from about 56 minutes to about 35 (`#588 <https://github.com/selfpatch/ros2_medkit/pull/588>`_, `#590 <https://github.com/selfpatch/ros2_medkit/pull/590>`_)
* Config-less fault triggers: a threshold rule declared at runtime raises a fault when a data value crosses it and clears the fault when the value comes back. Rules are managed on Apps over ``GET`` and ``POST`` ``/apps/{app_id}/fault-triggers`` and ``DELETE`` ``/apps/{app_id}/fault-triggers/{trigger_id}``, and survive a restart when ``fault_triggers.storage.path`` names a database. The engine needs at least one loaded plugin, so ``fault_triggers.enabled`` (default true) is necessary rather than sufficient; ``fault_triggers.poll_interval_ms`` (default 1000) is floored at 50 ms and a lower value is reported. This is a separate facility from the SOVD notification ``/triggers`` (`#544 <https://github.com/selfpatch/ros2_medkit/pull/544>`_)
* An aggregating gateway can authenticate to its peers. ``aggregation.peer_auth_header`` carries the credential this gateway presents on connections it opens on its own behalf - the peer health check, the entity fetch, the fault-stream relay, and any forward whose caller sent no credential to pass on. Where ``forward_auth`` is enabled and the caller did send one, that token wins, so the peer keeps being told the end user. The header is empty by default, and is deliberately withheld from peers found by mDNS discovery rather than configured explicitly. The value is redacted from the configurations API alongside ``auth.jwt_secret`` and ``auth.clients``, so reading configuration back cannot disclose it (`#638 <https://github.com/selfpatch/ros2_medkit/pull/638>`_)
* A secure-by-default field profile ships as ``gateway_params.secure.yaml``, together with a hardening checklist. It turns on JWT authentication, TLS, restricted CORS and rate limiting, so it needs certificates and credentials provisioned before use and is not a drop-in replacement for the default profile (`#485 <https://github.com/selfpatch/ros2_medkit/pull/485>`_)
* The fault SSE stream carries ``auto_cleared_codes``. A consumer can now see which correlated symptom faults were cleared along with their root cause, which previously happened without any event of their own (`#573 <https://github.com/selfpatch/ros2_medkit/pull/573>`_)
* **Breaking:** an action execution now belongs to the entity it was started on. Reading, stopping or cancelling an execution through a different entity returns ``404`` instead of being served, and an execution listing is filtered to the executions the addressed entity owns. An execution id used to work as a global handle (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* **Breaking:** ``GET <entity-path>/docs`` is readable by ``viewer`` rather than ``admin``. The permission table is now derived from the route registrations instead of a hand-maintained literal, and this route's derived pattern places it with the other read paths. Only reachable where ``auth.enabled`` is true (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* The OpenAPI document is derived from the code that serves the routes rather than declared beside it: the success status and its schema come from the handler's return type, the ``Location`` header follows from that status, a feature gate declares the ``501`` it returns, the lock contract and the RBAC permission table are read out of the registrations, and each ``<entity-path>/docs`` sub-document is a projection of the paths that path actually serves. The rule and what is deliberately still declared by hand are written down in ``design/openapi_derivation.rst`` (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_, `#583 <https://github.com/selfpatch/ros2_medkit/issues/583>`_)
* A build with ``BUILD_TESTING=ON`` records every status the gateway puts on the wire, and an integration sweep driven from the served document asserts that each one is declared. The sweep refuses to pass vacuously: operations it could not reach must match a declared list, and it requires a minimum spread of error sites. The recorder is compiled out of the published image (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* Statuses a caller receives, corrected: a configuration value that cannot be converted to the parameter's ROS type answers ``400`` rather than ``500``; a fault manager that refuses a fault lookup or clear answers ``404``, with ``503`` reserved for a transport that gave no answer at all; a ``config_id`` past the published bound answers ``400`` on ``DELETE`` as it already did on the other verbs; and an operation-execution listing resolves on Areas and Functions instead of reporting ``404`` (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* ``POST`` on triggers, cyclic subscriptions and fault triggers returns a usable ``Location``, and every ``Location`` is canonicalised - a request with a trailing slash used to yield a URI that answered ``404`` (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* Entity detail responses advertise ``data-categories`` and ``data-groups`` on every entity type, ``locks`` on components and apps where locking is configured, and ``fault-triggers`` on apps; the ``capabilities`` array now lists the collections each entity type actually serves. Two operation ids are added, ``getCapabilityDescription`` and ``getScopedCapabilityDescription``; no existing operation id was renamed and no route was added to or removed from the served API (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* The root endpoint list includes plugin-mounted routes, and an SSE cyclic-subscription error frame carries ``vendor_code`` alongside its ``error_code`` (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* In-flight update tasks are drained before their notifier is destroyed, closing a shutdown race (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* Contributors: @bburda, @mfaferek93, @YueBit

0.6.0 (2026-06-22)
------------------
* SOVD entity status and lifecycle control endpoints: ``GET /apps/{id}/status`` and ``GET /components/{id}/status``, plus lifecycle control routes backed by a new ``LifecycleProvider`` plugin interface and plugin-manager routing. Control returns ``501 Not Implemented`` until a provider is registered; the routes are RBAC-gated, advertised via a ``status`` link on app and component detail, and declared under the OpenAPI ``Lifecycle`` tag (`#437 <https://github.com/selfpatch/ros2_medkit/pull/437>`_)
* Accurate app and component status: app status is read from the managed-node lifecycle state through a ``GetState``-backed reader, and a component reports ``notReady`` when all hosted apps are offline while staying ``ready`` as long as it is reachable (`#455 <https://github.com/selfpatch/ros2_medkit/pull/455>`_)
* Bounded the executor and HTTP server thread pools, sized to the cold-wait plus SSE budget, with misconfiguration guards and a bounded keep-alive timeout (`#457 <https://github.com/selfpatch/ros2_medkit/pull/457>`_)
* Startup discovery summary logged at boot, with an empty-graph warning when no entities are discovered (`#438 <https://github.com/selfpatch/ros2_medkit/pull/438>`_)
* Bounded the unsupported-message-type cache and exposed its size; unknown message types now warn once instead of on every sample (`#450 <https://github.com/selfpatch/ros2_medkit/pull/450>`_)
* OpenAPI query parameters are derived from a typed query contract, tightening the query-parameter schema and its regression gate (`#417 <https://github.com/selfpatch/ros2_medkit/pull/417>`_)
* ``PluginContext`` can aggregate peer faults across daisy-chained gateways through the SOVD service interface (`#419 <https://github.com/selfpatch/ros2_medkit/pull/419>`_)
* Single-command bringup of the local medkit stack via ``bringup.launch.py`` and ``bringup_params.yaml`` (`#439 <https://github.com/selfpatch/ros2_medkit/pull/439>`_)
* Docker image enables CORS for the documented web UI path and uses explicit web UI origins instead of wildcard CORS (`#452 <https://github.com/selfpatch/ros2_medkit/pull/452>`_)
* Docker image bundles the CycloneDDS RMW as an opt-in alternative implementation (`#451 <https://github.com/selfpatch/ros2_medkit/pull/451>`_)
* Native gateway launch enables web UI CORS by default and honors the CORS settings from a supplied ``config_file`` (`#461 <https://github.com/selfpatch/ros2_medkit/pull/461>`_)
* Incremental, embedded-hardened entity cache: ``ThreadSafeEntityCache`` stores entities in a fixed-capacity ``SlotStore`` object pool indexed by open-addressed flat hash maps, and ``update_all`` reconciles the discovery output by id (add / remove / change only) so steady-state refresh does zero structural allocations. Capacity is reserved via ``entity_cache.capacity`` (default 256) and cache stats are exposed on ``/health`` as ``x-medkit-entity-cache``. Discovery refreshes are debounced via ``discovery.refresh_debounce_ms`` (default 1000) and operation ``type_info`` schemas resolve lazily, cutting gateway CPU under graph churn roughly 4x. Entity detail ``operations[]`` no longer embeds schemas eagerly; the schemas remain on the ``/operations`` resource (`#462 <https://github.com/selfpatch/ros2_medkit/pull/462>`_)
* Contributors: @bburda, @mfaferek93

0.5.0 (2026-06-08)
------------------

**Breaking Changes:**

* Typed router refactor. ``HandlerContext`` no longer carries
  ``send_json`` / ``send_error`` / ``send_plugin_error`` / ``send_dto`` /
  ``parse_body``: handlers return ``http::Result<TResponse>`` and the
  framework owns response writing through ``RouteRegistry``. The raw
  ``void(httplib::Request, httplib::Response)`` ``RouteRegistry`` lambda
  overloads are removed - call sites must use the typed
  ``reg.get<T>`` / ``reg.post<TBody, T>`` / ``reg.del<T>`` overloads, the
  multi-shape ``reg.post_alternates<TBody, TAlt...>`` /
  ``reg.del_alternates<TAlt...>``, or one of the named escape hatches
  (``reg.sse`` / ``reg.binary_download`` / ``reg.multipart_upload<T>`` /
  ``reg.static_asset`` / ``reg.docs_endpoint`` / ``reg.docs_subtree``).
  ``static_assert(dto::has_dto_shape_v<T>)`` gates every typed overload, so
  non-DTO return types fail at compile time. The plugin ABI is unaffected:
  ``PluginResponse`` keeps its ``send_json`` / ``send_error`` surface and
  now routes through the same internal ``http::detail::write_json_body``
  primitive as the framework, so plugin wire format is unchanged
  (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* Provider ABI typed. ``FaultProvider``, ``DataProvider``,
  ``OperationProvider``, and ``UpdateProvider::get_update`` return typed
  DTO envelopes (``FaultListResult`` / ``FaultDetailResult`` /
  ``FaultClearResult`` / the matching ``Data*Result`` and
  ``Operation*Result`` shapes / ``UpdateStatusResult``) instead of raw
  ``tl::expected<nlohmann::json, ErrorInfo>``. The wire bytes are
  byte-identical because each envelope wraps an opaque ``content`` object
  emitted verbatim by ``JsonWriter``; commercial and out-of-tree plugins
  must wrap their existing JSON in the matching envelope type
  (mechanical: ``Result.content = std::move(json_payload)``). The plugin
  ABI itself (``PluginRoute`` shape, ``PluginResponse`` ctor, plugin api
  version) is locked by ``test_plugin_abi_conformance`` and is unchanged
  (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* ``SchemaWriter`` emits optional DTO fields as
  ``anyOf: [<inner>, {type: "null"}]`` (the OpenAPI 3.1 idiom) instead of
  ``nullable: true``. Generated clients see ``T | null`` for every optional
  field rather than ``T | undefined``. Wire format is unchanged - the
  gateway still omits absent optional fields, and ``JsonReader`` continues
  to accept absent fields; the schema change only opts the published spec
  into round-tripping a literal ``null`` value cleanly for clients that
  prefer to send one. As part of this, a handful of fields that were
  previously emitted as an explicit JSON ``null`` when absent are now omitted
  entirely (consistent with the optional-omission policy): the script
  execution fields ``progress`` / ``started_at`` / ``completed_at`` /
  ``parameters`` / ``error`` (``GET .../scripts/{id}/executions/{eid}``) and
  the script ``parameters_schema`` field (``GET .../scripts/{id}``). Clients
  that tested ``field === null`` or relied on the key always being present must
  treat an absent key the same as ``null``
  (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* Synchronous operation-execution service-call failures
  (``POST /api/v1/{entity-path}/operations/{id}/executions`` when the underlying
  ROS 2 service call fails) now return the standard SOVD ``GenericError`` envelope
  (``{"error_code": "vendor-error", "vendor_code":
  "x-medkit-ros2-service-unavailable", "message": "Service call failed", ...}``,
  HTTP status 500 unchanged) instead of the previous bespoke nested
  ``{"error": {"code", "message", "details"}}`` object. This aligns the one
  remaining non-standard error path with every other gateway error; clients that
  parsed ``error.code`` / ``error.details`` for this specific failure must read
  ``vendor_code`` / ``parameters`` instead
  (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* ``GET /api/v1/{entity-path}/data`` now publishes the opaque ``DataListResult``
  schema (``{type: object, additionalProperties: true, x-medkit-opaque: true}``),
  matching how ``GET .../faults`` already publishes ``FaultListResult``. The wire
  payload is unchanged for runtime (ROS 2) entities - it is still
  ``{"items": [...], "x-medkit": {...}}`` built from the typed
  ``Collection<DataItem, DataListXMedkit>`` - but for plugin-owned entities the
  provider's free-form per-item shape now passes through verbatim instead of
  being re-parsed into ``Collection<DataItem>``. This fixes a regression in which
  plugin per-item fields (the OPC-UA plugin's ``value`` / ``unit`` / ``data_type``
  / ``writable``) were silently dropped by the typed re-parse. Clients that
  generated a typed ``DataItem`` model from the previous spec for this route now
  see an opaque object instead
  (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* Entity responses (areas, components, apps, functions - list items and detail)
  now always carry a top-level ``type`` discriminator (an enum of
  ``area`` / ``component`` / ``app`` / ``function``). Previously list items had no
  ``type`` and detail responses exposed it only inside ``x-medkit.entityType``.
  Additive and tolerant-client-safe; consumers keying on the entity kind can now
  read the top-level ``type``
  (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* ``ros2_medkit_msgs/srv/ClearFault`` request gains a ``bool skip_correlation_auto_clear`` field (see the per-entity fault scope entry below for the in-tree motivation). Adding a request field changes the service type hash, so out-of-tree callers that invoke the service directly (for example ``ros2 service call /fault_manager/clear_fault ros2_medkit_msgs/srv/ClearFault ...`` as documented in the ``ros2_medkit_fault_manager`` README) must rebuild against the new ``ros2_medkit_msgs`` to keep talking to ``fault_manager``. The in-tree gateway client and server are updated together (`#395 <https://github.com/selfpatch/ros2_medkit/issues/395>`_)
* Per-entity fault routes are now correctly scoped to the entity's hosted apps. ``GET /api/v1/{entity-path}/faults/{fault_code}``, ``DELETE /api/v1/{entity-path}/faults/{fault_code}``, ``GET /api/v1/{entity-path}/faults``, and ``DELETE /api/v1/{entity-path}/faults`` previously fell back to a prefix match against the entity's ``namespace_path``; when that was empty (host-derived / synthetic components, manifest components without a ``namespace`` field, Areas, Functions, and Apps with a wildcard ``ros_binding.namespace_pattern``) the scope filter was silently disabled and the routes exposed - and on ``DELETE``, cleared - faults reported by apps that belonged to entirely different entities. All four handlers now resolve the addressed entity to its hosted-app FQN set (via the new ``HandlerContext::resolve_entity_source_fqns`` helper) and apply a strict all-sources scope check: a fault counts as in scope only when **every** entry in its ``reporting_sources`` is owned by the entity (exact FQN match, or strict path-child via ``<fqn>/...``). Per-fault routes return ``404 Resource Not Found`` for any fault that fails the check; collection routes return an empty ``items`` array. The underlying ``GetFault.srv`` contract is unchanged; ``ClearFault.srv`` gains a new ``skip_correlation_auto_clear`` request flag so per-entity DELETE can opt out of cascade-clearing correlated symptom fault codes that may live in other entities. Per-entity collection responses no longer include the global ``muted_count`` / ``cluster_count`` / ``muted_faults`` / ``clusters`` correlation metadata; those remain on the global ``GET /api/v1/faults`` route. Behavior changes visible to clients: (a) faults reported by apps outside the addressed entity are no longer returned or cleared via that entity's route, (b) **mixed-source** faults that include at least one out-of-entity reporter are likewise rejected with ``404`` on per-fault routes and excluded from per-entity collection responses (use the global ``GET /api/v1/faults`` to see them), (c) per-entity DELETE no longer cascade-clears correlated symptoms outside the entity (`#395 <https://github.com/selfpatch/ros2_medkit/issues/395>`_)
* ``GET /api/v1/updates/{id}/status`` no longer returns ``404`` for a registered-but-idle package; ``POST /api/v1/updates`` now seeds a ``pending`` status, so the endpoint returns ``200 {"status": "pending"}`` immediately after registration. ``404`` is reserved for packages that are not registered. Clients that used ``404`` as a signal for "registered but nothing started yet" must adapt (`#378 <https://github.com/selfpatch/ros2_medkit/issues/378>`_)

**Features:**

* Typed ``fan_out_collection<T>`` aggregating helper replaces raw-JSON ``merge_peer_items`` on the typed collection routes (data, operations, config, logs). Peer items are decoded via ``dto::JsonReader<T>``; items that fail validation are removed from the merged ``items`` array, recorded in ``x-medkit.peer_dropped_items`` with the JsonReader error plus a best-effort ``source_id``, and logged at ``WARN``. Items that parse successfully are re-serialized through the local ``dto::JsonWriter<T>``, so any peer-supplied fields outside the local DTO schema are dropped from the merged response (the previous raw passthrough preserved unknown peer fields verbatim). Previously, malformed peer items silently disappeared into the merged response; fleet operators can now detect inter-gateway schema drift directly on the wire (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* ``Collection<T, XMedkitT>`` is now a 2-parameter template. Domain list endpoints (faults, config, logs) reference their richer per-domain collection x-medkit struct (``FaultListXMedkit``, ``ConfigListXMedkit``, ``LogListXMedkit``) directly in the published schema instead of the generic ``XMedkitCollection``, so generated clients see aggregation counts, peer provenance, and ``peer_dropped_items`` from the schema. The data list builds the same typed ``Collection<DataItem, DataListXMedkit>`` internally (so the wire still carries those fields) but publishes the opaque ``DataListResult`` envelope, because plugin-owned data entities can return vendor per-item fields the typed item schema cannot describe (see the data-list breaking-change entry above) (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* New ``opaque_object("key", &T::field)`` DTO field descriptor in ``dto/contract.hpp``. Binds a ``nlohmann::json`` member as a typed "any JSON object" field: ``JsonWriter`` emits it verbatim, ``JsonReader`` rejects scalars / arrays / null, ``SchemaWriter`` emits ``{type: object, additionalProperties: true, x-medkit-opaque: true}``. Used for fields whose runtime shape is decided by an upstream component the gateway cannot introspect (live ROS message payloads, plugin-defined fault envelopes, action results) (`#403 <https://github.com/selfpatch/ros2_medkit/issues/403>`_)
* ``GET /api/v1/faults/stream`` event payloads now carry an optional ``x-medkit`` SOVD payload-extension object with ``entity_type`` and ``entity_id`` fields. When the gateway can resolve the fault's first reporting source back to a SOVD entity (via the manifest-mode linking index, or a runtime-mode last-segment match against an existing App), consumers can hit ``/{entity_type}/{entity_id}/bulk-data/rosbags/{fault_code}`` directly instead of HEAD-probing every entity. Resolution is snapshotted at event arrival, so a discovery refresh between enqueue and stream-out cannot retroactively change the entity reported to consumers. The ``x-medkit`` object is omitted entirely when no entity can be resolved, so existing SSE consumers ignore the addition (`#380 <https://github.com/selfpatch/ros2_medkit/issues/380>`_)
* Plugin API version bumped to v7. Adds ``PluginContext::notify_entities_changed(EntityChangeScope)`` lifecycle hook for plugins that mutate the entity surface at runtime; default no-op keeps v6 source code compiling unchanged against v7 headers. Binary compatibility is not provided: the plugin loader uses a strict equality check on ``plugin_api_version()``, so out-of-tree plugins must be recompiled (`#376 <https://github.com/selfpatch/ros2_medkit/issues/376>`_)
* New ``discovery.manifest.fragments_dir`` parameter: gateway scans the directory for ``*.yaml`` / ``*.yml`` fragment files on every manifest load / reload and merges apps, components, and functions on top of the base manifest. Fragments are forbidden from declaring top-level ``areas``, ``metadata``, ``discovery``, ``scripts``, ``capabilities``, or ``lock_overrides`` - those stay in the base manifest. Presence of any forbidden key (including empty-valued ones like ``areas: []``) is reported as a ``FRAGMENT_FORBIDDEN_FIELD`` validation error that fails the load / reload. Unknown top-level keys (typos such as ``app:`` vs ``apps:``) are ignored with a warning log. Files merged in alphabetical order for deterministic duplicate-id errors (`#376 <https://github.com/selfpatch/ros2_medkit/issues/376>`_)
* Fragment files are size-capped at 1 MiB (``ManifestParser::kMaxFragmentBytes``) before being read into memory, and any symlink resolving outside the canonical ``fragments_dir`` is skipped with a warning, so misconfigurations or symlink-based escapes cannot hand arbitrary bytes to the YAML parser (`#376 <https://github.com/selfpatch/ros2_medkit/issues/376>`_)
* All-or-nothing fragment semantics: a single malformed or forbidden fragment fails the entire load / reload and keeps the previously-loaded manifest active (`#376 <https://github.com/selfpatch/ros2_medkit/issues/376>`_)
* ``ManifestParser::parse_fragment_file`` convenience entrypoint that injects a synthetic ``manifest_version`` header when the fragment omits one
* See ``design/plugin_entity_notifications.rst`` for the lifecycle, merge-rule, and plugin-side write-contract walkthrough
* New ``GET /api/v1/apps/{app_id}/belongs-to`` discovery endpoint returning the areas and components an app belongs to; the ``belongs-to`` URI is advertised on ``GET /apps/{app_id}`` (`#196 <https://github.com/selfpatch/ros2_medkit/issues/196>`_)
* Pool-backed ``TopicDataProvider`` for live topic data: a shared subscription pool owned by a single-writer executor node, with LRU and idle eviction and publisher-QoS matching, replacing per-request subscriptions. Pool and executor health are surfaced as the ``x-medkit-subscription-executor`` vendor-extension stats on ``GET /api/v1/health``, read atomically so ``/health`` never blocks under load (`#384 <https://github.com/selfpatch/ros2_medkit/issues/384>`_)
* ``GET /api/v1/updates/{id}/status`` exposes the update lifecycle ``phase`` under the response ``x-medkit`` object
* ``gateway.launch.py`` and ``gateway_https.launch.py`` accept a ``config_file`` launch argument pointing at an external parameter YAML. Parameters present in the file override the matching gateway defaults; parameters the file omits keep their launch defaults instead of being reset (`#408 <https://github.com/selfpatch/ros2_medkit/pull/408>`_)
* Plugin-facing headers are httplib-free across the ``.so`` boundary: the handler-result vocabulary (``Result``, ``NoContent``, ``Forwarded``, ``ValidatorResult``, ``ResponseAttachments``) moved to a new leaf header ``http/handler_result.hpp`` so provider and DTO interfaces no longer transitively include ``<httplib.h>``. Out-of-tree plugins built against the installed gateway (build-farm / Docker topology, where the vendored httplib is not on the include path) compile again; no ABI, wire, or behaviour change. A pre-push gate and CI scan keep the plugin-facing headers httplib-free (`#411 <https://github.com/selfpatch/ros2_medkit/pull/411>`_)
* Contributors: @bburda, @eclipse0922, @evTessellate, @mfaferek93

0.4.0 (2026-03-20)
------------------

**Breaking Changes:**

* ``GET /version-info`` response key renamed from ``sovd_info`` to ``items`` for SOVD alignment (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* ``GET /`` root endpoint restructured: ``endpoints`` is now a flat string array, added ``capabilities`` object, ``api_base`` field, and ``name``/``version`` top-level fields (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* Default rosbag storage format changed from ``sqlite3`` to ``mcap`` (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* Plugin API version bumped to v4 - added ``ScriptProvider``, locking API, and extended ``PluginContext`` with entity snapshot, fault listing, and sampler registration
* ``GraphProviderPlugin`` extracted to separate ``ros2_medkit_graph_provider`` package

**Features:**

*Discovery & Merge Pipeline:*

* Layered merge pipeline for hybrid discovery with per-layer, per-field-group merge policies (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* Gap-fill configuration: control heuristic entity creation with ``allow_heuristic_*`` options and namespace filtering (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* Plugin layer: ``IntrospectionProvider`` now wired into discovery pipeline via ``PluginLayer`` (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* ``/health`` endpoint includes merge pipeline diagnostics (layers, conflicts, gap-fill stats) (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* Entity detail responses now include ``logs``, ``bulk-data``, ``cyclic-subscriptions`` URIs (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* Entity capabilities fix: areas and functions now report correct resource collections (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* ``discovery.manifest.enabled`` / ``discovery.runtime.enabled`` parameters for hybrid mode
* ``NewEntities.functions`` - plugins can now produce Function entities
* ``GET /apps/{id}/is-located-on`` endpoint for reverse host lookup (app to component)
* Beacon discovery plugin system - push-based entity enrichment via ROS 2 topic
* ``x-medkit-topic-beacon`` and ``x-medkit-param-beacon`` vendor extension REST endpoints
* Linux introspection plugins: procfs, systemd, and container plugins via ``x-medkit-*`` vendor endpoints (`#263 <https://github.com/selfpatch/ros2_medkit/pull/263>`_)

*Locking:*

* SOVD-compliant resource locking: acquire, release, extend with session tracking and expiration
* Lock enforcement on all mutating handlers (PUT, POST, DELETE)
* Per-entity lock configuration via manifest YAML with ``required_scopes``
* Lock API exposed to plugins via ``PluginContext``
* Automatic cyclic subscription cleanup on lock expiry
* ``LOCKS`` capability in entity descriptions

*Scripts:*

* SOVD script execution endpoints: CRUD for scripts and executions with subprocess execution
* ``ScriptProvider`` plugin interface for custom script backends
* ``DefaultScriptProvider`` with manifest + filesystem CRUD, argument passing, and timeout
* Manifest-defined scripts: ``ManifestParser`` populates ``ScriptsConfig.entries`` from manifest YAML
* ``allow_uploads`` config toggle for hardened deployments
* RBAC integration for script operations

*Logging:*

* ``LogProvider`` plugin interface for custom log backends (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)
* ``LogManager`` with ``/rosout`` ring buffer and plugin delegation
* ``/logs`` and ``/logs/configuration`` endpoints
* ``LOGS`` capability in discovery responses
* Configurable log buffer size via parameters
* Area and function log endpoints with namespace aggregation (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)

*Triggers:*

* Condition-based triggers with CRUD endpoints, SSE event streaming, and hierarchy matching
* ``TriggerManager`` with ``ConditionEvaluator`` interface and 4 built-in evaluators (OnChange, OnChangeTo, EnterRange, LeaveRange)
* ``ResourceChangeNotifier`` for async dispatch from FaultManager, UpdateManager, and OperationManager
* ``TriggerTopicSubscriber`` for data trigger ROS 2 topic subscriptions
* Persistent trigger storage via SQLite with restore-on-restart support
* ``TriggerTransportProvider`` plugin interface for custom trigger delivery

*OpenAPI & Documentation:*

* ``RouteRegistry`` as single source of truth for routes and OpenAPI metadata
* ``OpenApiSpecBuilder`` for full OpenAPI 3.1.0 document assembly with ``SchemaBuilder`` and ``PathBuilder``
* Compile-time Swagger UI embedding (``ENABLE_SWAGGER_UI``)
* Named component schemas with ``$ref``, clean ``operationId`` values, endpoint descriptions, ``GenericError`` schema refs, ``info.contact``, Spectral-clean output, multipart upload schemas, static spec caching
* SOVD compliance documentation with resource collection support matrix (`#258 <https://github.com/selfpatch/ros2_medkit/pull/258>`_)

*Other:*

* Multi-collection cyclic subscription support (data, faults, logs, configurations, update-status)
* Generation-based caching for capability responses via ``CapabilityGenerator``
* ``PluginContext::get_child_apps()`` for Component-level aggregation
* Sub-resource RBAC patterns for all collections
* Auto-populate gateway version from ``package.xml`` via CMake
* Namespaced fault manager integration - ``FaultManagerPaths`` resolves service/topic names for custom namespaces
* Grouped ``fault_manager.*`` parameter namespace for cleaner configuration

**Build:**

* Extracted shared cmake modules into ``ros2_medkit_cmake`` package (`#294 <https://github.com/selfpatch/ros2_medkit/pull/294>`_)
* Auto-detect ccache for faster incremental rebuilds
* Precompiled headers for gateway package
* Centralized clang-tidy configuration (opt-in locally, mandatory in CI)

**Tests:**

* Unit tests for DiscoveryHandlers, OperationHandlers, ScriptHandlers, LockHandlers, LockManager, ScriptManager, DefaultScriptProvider
* Comprehensive integration tests for locking, scripts, graph provider plugin, beacon plugins, OpenAPI/docs, logging, namespaced fault manager
* Contributors: @bburda

0.3.0 (2026-02-27)
------------------

**Features:**

* Gateway plugin framework with dynamic C++ plugin loading (`#237 <https://github.com/selfpatch/ros2_medkit/pull/237>`_)
* Software updates plugin with 8 SOVD-compliant endpoints (`#237 <https://github.com/selfpatch/ros2_medkit/pull/237>`_, `#231 <https://github.com/selfpatch/ros2_medkit/pull/231>`_)
* SSE-based periodic data subscriptions for real-time streaming without polling (`#223 <https://github.com/selfpatch/ros2_medkit/pull/223>`_)
* Global ``DELETE /api/v1/faults`` endpoint (`#228 <https://github.com/selfpatch/ros2_medkit/pull/228>`_)
* Return HEALED/PREPASSED faults via status filter (`#218 <https://github.com/selfpatch/ros2_medkit/pull/218>`_)
* Bulk data upload and delete endpoints (`#216 <https://github.com/selfpatch/ros2_medkit/pull/216>`_)
* Token-bucket rate limiting middleware, configurable per-endpoint (`#220 <https://github.com/selfpatch/ros2_medkit/pull/220>`_)
* Reduce lock contention in ConfigurationManager (`#194 <https://github.com/selfpatch/ros2_medkit/pull/194>`_)
* Cache component topic map to avoid per-request graph rebuild (`#212 <https://github.com/selfpatch/ros2_medkit/pull/212>`_)
* Require cpp-httplib >= 0.14 in pkg-config check (`#230 <https://github.com/selfpatch/ros2_medkit/pull/230>`_)
* Add missing ``ament_index_cpp`` dependency to ``package.xml`` (`#191 <https://github.com/selfpatch/ros2_medkit/pull/191>`_)
* Unit tests for HealthHandlers, DataHandlers, and AuthHandlers (`#232 <https://github.com/selfpatch/ros2_medkit/pull/232>`_, `#234 <https://github.com/selfpatch/ros2_medkit/pull/234>`_, `#233 <https://github.com/selfpatch/ros2_medkit/pull/233>`_)
* Standardize include guards to ``#pragma once`` (`#192 <https://github.com/selfpatch/ros2_medkit/pull/192>`_)
* Use ``foreach`` loop for CMake coverage flags (`#193 <https://github.com/selfpatch/ros2_medkit/pull/193>`_)
* Migrate ``ament_target_dependencies`` to compat shim for Rolling (`#242 <https://github.com/selfpatch/ros2_medkit/pull/242>`_)
* Multi-distro CI support for ROS 2 Humble, Jazzy, and Rolling (`#219 <https://github.com/selfpatch/ros2_medkit/pull/219>`_, `#242 <https://github.com/selfpatch/ros2_medkit/pull/242>`_)
* Contributors: @bburda, @eclipse0922, @mfaferek93

0.2.0 (2026-02-07)
------------------
* Initial rosdistro release
* HTTP REST gateway for ros2_medkit diagnostics system
* SOVD-compatible entity discovery with four entity types:

  * Areas, Components, Apps, Functions
  * HATEOAS links and capabilities in all responses
  * Relationship endpoints (subareas, subcomponents, related-apps, hosts)

* Three discovery modes:

  * Runtime-only: automatic ROS 2 graph introspection
  * Manifest-only: YAML manifest with validation (11 rules)
  * Hybrid: manifest as source of truth + runtime linking

* REST API endpoints:

  * Fault management: GET/POST/DELETE /api/v1/faults
  * Data access: topic sampling via GenericSubscription
  * Operations: service calls and action goals via GenericClient
  * Configuration: parameter get/set via ROS 2 parameter API
  * Snapshots: GET /api/v1/faults/{code}/snapshots
  * Rosbag: GET /api/v1/faults/{code}/snapshots/bag

* Server-Sent Events (SSE) at /api/v1/faults/stream:

  * Multi-client support with thread-safe event queue
  * Keepalive, Last-Event-ID reconnection, configurable max_clients

* JWT-based authentication with configurable policies
* HTTPS/TLS support via OpenSSL and cpp-httplib
* Native C++ ROS 2 serialization via ros2_medkit_serialization (no CLI dependencies)
* Contributors: Bartosz Burda, Michal Faferek
