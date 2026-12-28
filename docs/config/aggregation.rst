Aggregation Configuration
=========================

This reference describes all aggregation-related configuration options for
multi-instance peer aggregation in ros2_medkit_gateway.

.. contents:: Table of Contents
   :local:
   :depth: 2

Overview
--------

Aggregation allows multiple gateway instances to federate their entity trees
into a single unified API. A primary gateway merges entities from peer gateways
and transparently forwards requests for remote entities.

All aggregation parameters are under the ``aggregation`` key in
``gateway_params.yaml`` or can be set via ROS 2 parameters.

Quick Start
-----------

.. code-block:: bash

   # Enable aggregation with a static peer
   ros2 run ros2_medkit_gateway gateway_node --ros-args \
       -p aggregation.enabled:=true \
       -p aggregation.peer_urls:="['http://192.168.1.10:8080']" \
       -p aggregation.peer_names:="['peer_b']"

Or in ``gateway_params.yaml``:

.. code-block:: yaml

   ros2_medkit_gateway:
     ros__parameters:
       aggregation:
         enabled: true
         peer_urls: ["http://192.168.1.10:8080"]
         peer_names: ["peer_b"]

Core Parameters
---------------

.. list-table::
   :header-rows: 1
   :widths: 30 10 10 50

   * - Parameter
     - Type
     - Default
     - Description
   * - ``aggregation.enabled``
     - bool
     - ``false``
     - Master switch for peer aggregation. When disabled, the gateway operates
       in standalone mode with no peer communication.
   * - ``aggregation.timeout_ms``
     - int
     - ``2000``
     - Connect budget for every peer call, capped at 1000 ms whatever is set
       (a peer that cannot complete a TCP handshake in a second is out of reach
       whatever the request wanted), and the read budget for reading a
       peer's description of itself: entity fetching and the collection fan-out
       a client waits on across every peer at once. Increase for high-latency
       networks. The health check caps its read budget at 1000 ms too, because
       an unresponsive peer is unhealthy whether the gateway waits one second
       or five. A ``/health`` that fails is asked once more at once, and only
       a second failure in a row marks the peer offline: one late answer from
       a peer with every worker busy would otherwise drop it from every
       fan-out until the next refresh. A failing check therefore takes up to
       twice its budget. A peer's host name is resolved within the connect budget, by
       this gateway before the call rather than by its HTTP client inside it,
       so a resolver that does not answer costs a call at most that budget: the
       call fails as the peer being unreachable, naming the host. A read budget
       bounds each read, not the
       answer: ``aggregation.request_deadline_ms`` bounds the whole of it, and
       shutdown cancels every peer call in flight.
       Range 100-600000; a value outside it is clamped to the nearest end, and
       the clamp is logged when aggregation is enabled.
   * - ``aggregation.forward_timeout_ms``
     - int
     - ``15000``
     - Read budget for a forwarded request - an operation execution, or a read
       of a large resource - on the gateway that owns it. What this waits for
       is the peer doing that work, so it is sized above a peer gateway's own
       ``service_call_timeout_sec`` default of 10 s. A value below
       ``aggregation.timeout_ms`` is raised to it and the change is logged: a
       forwarded request must not be cut off sooner than a metadata read.
       Range 100-600000, clamped and logged as above.
   * - ``aggregation.write_timeout_ms``
     - int
     - ``5000``
     - Budget for pushing a request body to a peer. Raise it when forwarding
       large uploads over a slow link. Range 100-600000, clamped and logged as
       above.
   * - ``aggregation.request_deadline_ms``
     - int
     - ``30000``
     - The longest one request to a peer may run, from its connect to the last
       byte of the answer, however steadily the peer keeps sending: the budgets
       above each bound one read or write, and a peer that sends a byte inside
       every one of them would otherwise hold the request, and whatever waits
       on it, for as long as it likes. At the deadline the request is stopped
       and fails as a timeout: a forward answers ``504``, a fan-out names the
       peer ``timeout``, a refresh discards what it read of that peer. It
       bounds every request - the health check, each request of an entity
       fetch, a fan-out and a forward - but is never shorter, for a request,
       than its own connect, write and read budgets added up, so a forward is
       not cut before ``aggregation.forward_timeout_ms`` has run out. The
       health check keeps its own: its connect and read budgets added up,
       each capped at 1000 ms. The default leaves the 15 s forward budget room for a 10 MB
       answer over a slow link. Range 100-600000, clamped and logged as above.
   * - ``aggregation.fetch_deadline_ms``
     - int
     - ``10000``
     - The fixed part of the longest this gateway spends reading one peer's
       entities in one refresh, all its requests together; the limit is this
       plus ``aggregation.fetch_deadline_per_entity_ms`` for each entity the
       peer lists. A refresh publishes this gateway's own entities only after
       it has read every peer, so an overloaded ECU that answers every request
       slowly, each one inside ``aggregation.request_deadline_ms``, would
       otherwise delay this gateway's own entities for as long as the whole
       read takes. At the limit the request in progress is stopped and the
       peer is not read further this round: its last complete entity list
       stays (see Peer Refresh Completeness), a warning names the peer, the
       limit and both keys, and the local entities are published on time.
       Reading a peer takes one request per entity detail and nested list,
       each on a new connection. Measured on an x86 host, a peer at the caps
       (1000 entities of each type, 6004 requests) was read in 5-6.5 s
       unthrottled, about 1 ms per request, and in 13 s, about 2 ms per
       request, with the peer limited to 0.35 CPU.
       With the defaults the limit for a peer at the caps is 30 s. Raise
       either key when a very large or slow peer needs longer to be read
       whole: the warning comes back on every refresh while it does. The
       limit is wall-clock time, so reading the answers between requests
       counts too. It bounds the requests: one still running at the limit is
       stopped and none starts after it, but the answer that arrived last is
       still parsed, so a fetch can end after the limit by the time that
       parse takes. Range 100-600000, clamped and logged as above.
   * - ``aggregation.fetch_deadline_per_entity_ms``
     - int
     - ``5``
     - The part of the fetch limit that grows with the peer: this much more
       for each entity the peer's lists name, Areas, Components, Apps and
       Functions, nested ones included, counted as the lists are read. A
       fetch makes requests per entity, so a peer with more entities needs
       longer; at the caps (1000 entities of each type) the default adds
       20 s to ``aggregation.fetch_deadline_ms``. ``0`` leaves the fixed
       limit. Range 0-1000, clamped and logged as above.

.. note::

   The three budgets are separate because they bound different things. One value
   serving as connect, metadata read and forward read at once gives an
   operation on a peer the budget of a listing, and the peer is then reported
   as unavailable while it is still working. Raising that one value also
   cannot reach the write budget, which is its own key: before it existed the
   write timeout stayed at the HTTP client library's default and followed
   nothing.

mDNS Discovery Parameters
--------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 10 10 50

   * - Parameter
     - Type
     - Default
     - Description
   * - ``aggregation.announce``
     - bool
     - ``false``
     - Broadcast this gateway's presence via mDNS. Other gateways on the local
       network can discover this instance automatically. Opt-in to avoid
       surprising network behavior.
   * - ``aggregation.discover``
     - bool
     - ``false``
     - Browse for peer gateways via mDNS. When a new peer is found, it is
       automatically added to the peer list. Opt-in to avoid surprising
       network behavior.
   * - ``aggregation.mdns_service``
     - string
     - ``"_medkit._tcp.local"``
     - mDNS service type used for announcement and browsing. All gateways in
       the same aggregation cluster must use the same service type.
   * - ``aggregation.mdns_name``
     - string
     - ``""``
     - mDNS instance name for announcement and self-discovery filtering.
       Defaults to the system hostname (via ``gethostname()``). Must be unique
       per gateway instance. Set explicitly when running multiple gateways on
       the same host - otherwise they share the same hostname and filter each
       other out as "self".

.. _aggregation-security:

Security Parameters
--------------------

These parameters control authentication forwarding and transport security
for peer communication.

.. list-table::
   :header-rows: 1
   :widths: 30 10 10 50

   * - Parameter
     - Type
     - Default
     - Description
   * - ``aggregation.forward_auth``
     - bool
     - ``false``
     - Forward the client's ``Authorization`` header to peer gateways. When
       ``false`` (default), auth tokens are **never** sent to peers - this
       prevents token leakage to untrusted or mDNS-discovered peers. Only
       enable when all peers are trusted and share the same JWT configuration.

       Sharing the JWT configuration means the secret or key pair, the
       algorithm and the issuer, and also ``auth.token_expiry_seconds``. A
       forwarded token meets the
       peer's own rules. The whole token travels, and the peer's own table
       decides the role: the peer reads ``sub`` against its ``auth.clients``
       and grants the role listed there. Revocation is per gateway:
       ``POST /auth/revoke`` on the peer, with the refresh token and the
       credentials of the client it was issued to, records a token it did
       not issue as revoked there, for a client it lists, and the issuing
       gateway goes on accepting it. The peer keeps that record
       until the token's own ``exp`` plus the peer's access lifetime, by its
       own clock, in a per-client pool capped at
       ``auth.max_refresh_tokens_per_client`` (503 with ``Retry-After`` when
       full). Both ``exp`` values are read against the peer's clock, so a
       clock difference does not shorten it. With a shorter access lifetime
       than the issuer, the peer drops the record while access tokens the
       issuer minted near ``exp`` are still live. A stream or download
       forwarded to a peer completes like any other request; the re-check on
       each chunk applies where the response is served.
   * - ``aggregation.peer_auth_header``
     - string
     - ``""``
     - What this gateway presents as ``Authorization`` on connections it opens
       on its **own** behalf rather than for a request it is serving. The fault
       stream relay is the one that needs it: an aggregator holds one stream per
       peer, opened when the first local client attaches and shared by every
       client after it, so there is no single client whose token it could carry.
       It is presented on every connection this gateway opens for itself: the
       peer health check, the entity fetch behind aggregation, the relay, and
       any forward whose caller sent no credential to pass on. Leave it empty
       unless the peers require authentication; while it is empty, such a peer
       answers 401, is recorded as offline, and contributes neither entities
       nor events. A peer that lists ``GET /api/v1/health`` in
       ``auth.public_routes`` answers the health check with the reduced body
       instead. The aggregator then reads ``/api/v1/areas``, ``/components``,
       ``/apps`` and ``/functions``, the collections discovery starts with. A
       401 or 403 on one of them records the peer offline; all of them
       answering 2xx keeps it online. Either outcome is logged once, saying
       the peer did not accept the credential, and holds until the next such
       outcome or until a full ``/api/v1/health`` body shows the credential
       accepted. Any other answer to the reads (none, 429, 5xx) logs nothing
       and leaves that verdict as it was; before the first one, the peer is
       online. A failed health check marks the peer offline while it fails
       and does not clear the verdict.

       Sent **only to peers named in the configuration**. A peer discovered
       over mDNS never receives it, because it is not one the operator vouched
       for - so a discovered peer that requires authentication stays
       unreachable rather than being handed this gateway's credential. The
       value is redacted from the configurations API, like ``auth.jwt_secret``.
       ``ros2 param get`` reads it back as ``<set at start>`` or empty, and
       it cannot be changed at runtime.

       This is separate from ``forward_auth``, which forwards an end user's
       token per request. Where both apply, a caller's own token wins, so
       ``forward_auth`` goes on naming the end user to the peer.
   * - ``aggregation.require_tls``
     - bool
     - ``false``
     - Require HTTPS for all peer URLs. When ``true``, any peer URL using
       ``http://`` is rejected at startup (static peers) or on discovery
       (mDNS peers) with an ERROR log. When ``false``, ``http://`` peers
       produce a WARN log about cleartext communication.
   * - ``aggregation.peer_scheme``
     - string
     - ``"http"``
     - URL scheme used when constructing URLs for mDNS-discovered peers.
       mDNS SRV records provide hostname and port but not the URL scheme.
       Set to ``"https"`` when all peers use TLS. This does not affect
       static peer URLs (which include the scheme explicitly).
   * - ``aggregation.max_discovered_peers``
     - int
     - ``50``
     - Maximum number of peers that can be added via mDNS discovery. Range:
       1-1000, clamped with a warning. Prevents
       unbounded growth of the peer list from rogue mDNS announcements on the
       local network. Static peers (configured via ``peer_urls``/``peer_names``)
       do not count against this limit. When the limit is reached, additional
       discovered peers are rejected with a WARN log.
   * - ``aggregation.max_discovered_peer_slots``
     - int
     - ``1000``
     - How many names of peers found over mDNS the gateway remembers, so that a
       peer that announces itself again gets its slot in the peer order back,
       and with it the bare IDs it held (see :ref:`Entity Merge Behavior
       <aggregation-entity-merge>`). Range: ``aggregation.max_discovered_peers``
       (itself at most 1000) to 100000, clamped with a warning. With every
       slot taken, a new name takes the newest slot no listed peer holds: the names seen
       first keep their slots, and a stream of fresh names only cycles through
       the newest one, so the memory it takes stays bounded. A name that lost
       its slot is placed after the peers listed when it comes back. Static
       peers take no slot.
   * - ``aggregation.discovered_peer_expiry_ms``
     - int
     - ``240000``
     - How long a peer added via mDNS discovery may stay unhealthy before it
       is removed. The declaration retained for it (see
       :ref:`Peer Refresh Completeness <aggregation-peer-refresh-completeness>`)
       is removed with it. Range: 1000-86400000, clamped with a warning. The
       default is twice the 120 s TTL of the mDNS records a peer announces.
       Counted from the first refresh that finds the peer unhealthy, at its
       health check or when a read of it fails and a second health check fails
       too; a refresh that finds it healthy resets it. The removal is logged at
       WARN. The peer then leaves ``/health`` and the fan-outs, and its
       entities leave the tree. A removed peer that announces itself again is
       added again, in the place it had before, so it keeps the bare IDs it
       held (see :ref:`Entity Merge Behavior <aggregation-entity-merge>`).
       Static peers are never removed.

.. warning::

   When ``forward_auth`` is enabled but ``require_tls`` is disabled, the
   gateway logs a warning at startup. Authorization tokens may be sent to
   peers over cleartext HTTP, exposing them to network sniffers.

.. warning::

   When ``forward_auth`` is enabled, **all peers** (including mDNS-discovered
   ones) receive the client's auth token. A malicious peer on the local
   network could harvest these tokens. For production deployments:

   1. Set ``forward_auth: true`` only if all peers are trusted.
   2. Set ``require_tls: true`` to prevent tokens from flowing in cleartext.
   3. Set ``peer_scheme: "https"`` so mDNS-discovered peers also use TLS.
   4. Consider disabling mDNS discovery (``discover: false``) and using
      only static peers with known ``https://`` URLs.

Static Peers
------------

Static peers are configured as parallel arrays: ``peer_urls[i]`` pairs with
``peer_names[i]``. Both arrays must have the same length. Empty-string entries
are ignored.

.. list-table::
   :header-rows: 1
   :widths: 30 10 10 50

   * - Parameter
     - Type
     - Default
     - Description
   * - ``aggregation.peer_urls``
     - string[]
     - ``[""]``
     - List of peer gateway base URLs (e.g.,
       ``["http://192.168.1.10:8080", "http://192.168.1.11:8080"]``).
       Each URL must include the scheme and port.
   * - ``aggregation.peer_names``
     - string[]
     - ``[""]``
     - List of human-readable names for peers (e.g.,
       ``["arm_controller", "base_platform"]``).
       Used as prefix for collision resolution (e.g., ``peername__entity_id``)
       and in the routing table. Must be unique across all peers. Each name is
       checked against the entity ID rule (``A-Z``, ``a-z``, ``0-9``, ``_``,
       ``-``) at startup: one that breaks it is logged as a warning and the
       gateway starts, but its colliding entities are left out (see "A
       prefixed ID that is taken, or too long" below).

Scenario Examples
-----------------

Star Topology
~~~~~~~~~~~~~

One primary gateway aggregates from three subsystem gateways:

.. code-block:: yaml

   # Primary gateway (host-A, port 8080)
   ros2_medkit_gateway:
     ros__parameters:
       aggregation:
         enabled: true
         timeout_ms: 3000
         announce: false
         discover: false  # Use static peers only
         peer_urls: ["http://192.168.1.10:8080", "http://192.168.1.11:8080", "http://192.168.1.12:8080"]
         peer_names: ["arm_controller", "base_platform", "sensor_array"]

The leaf gateways do not need aggregation enabled - they serve their own
entities independently. Only the primary gateway needs aggregation.

Chain Topology
~~~~~~~~~~~~~~

Gateway A aggregates from B, which aggregates from C:

.. code-block:: yaml

   # Gateway A (top-level aggregator)
   ros2_medkit_gateway:
     ros__parameters:
       server:
         port: 8080
       aggregation:
         enabled: true
         peer_urls: ["http://gateway-b:8080"]
         peer_names: ["subsystem_b"]

.. code-block:: yaml

   # Gateway B (mid-level aggregator)
   ros2_medkit_gateway:
     ros__parameters:
       server:
         port: 8080
       aggregation:
         enabled: true
         peer_urls: ["http://gateway-c:8080"]
         peer_names: ["subsystem_c"]

.. code-block:: yaml

   # Gateway C (leaf - no aggregation needed)
   ros2_medkit_gateway:
     ros__parameters:
       server:
         port: 8080
       aggregation:
         enabled: false

Gateway A sees entities from A + B + C. Gateway B sees entities from B + C.

mDNS-Only Discovery
~~~~~~~~~~~~~~~~~~~~

Peer discovery with no static configuration. One gateway aggregates, the
others announce themselves:

.. code-block:: yaml

   # The aggregating gateway: finds the others
   ros2_medkit_gateway:
     ros__parameters:
       aggregation:
         enabled: true
         announce: false
         discover: true
         mdns_service: "_medkit._tcp.local"
         # No static peers - all discovery via mDNS

.. code-block:: yaml

   # Every other gateway: announces itself, aggregates nothing
   ros2_medkit_gateway:
     ros__parameters:
       aggregation:
         enabled: true
         announce: true
         discover: false
         mdns_service: "_medkit._tcp.local"

The aggregating gateway finds every announcing gateway on the same network
segment. When one stops, it sends an mDNS goodbye and the aggregating gateway
removes it automatically. Do not set ``announce`` and ``discover`` together on
several gateways: each would aggregate the others, which is a configuration
error (see :ref:`Health and Partial Results <aggregation-health-partial>`).

.. note::

   mDNS requires multicast network support. Docker containers using bridge
   networking may not support mDNS - use static peers or host networking
   instead.

Mixed Static + mDNS
~~~~~~~~~~~~~~~~~~~~

Combine static peers for known infrastructure with mDNS for dynamic discovery,
on the aggregating gateway:

.. code-block:: yaml

   ros2_medkit_gateway:
     ros__parameters:
       aggregation:
         enabled: true
         announce: false
         discover: true
         # Always connect to the base platform
         peer_urls: ["http://base-platform:8080"]
         peer_names: ["base_platform"]
         # Additional peers discovered via mDNS at runtime

.. note::

   By default, ``Authorization`` headers are **not** forwarded to peers
   (``forward_auth: false``). If your peers require authentication, set
   ``forward_auth: true`` and ensure all peers use the same JWT
   configuration. See :ref:`Security Parameters <aggregation-security>`
   for details on securing peer communication.

.. note::

   Role lists (``auth.roles.*``, see :ref:`role-lists`) are applied by the
   gateway the client talks to, on its own entity ids, before anything is
   forwarded. A request the lists refuse never reaches a peer, and a peer needs
   no lists of its own for that. An entity that a peer declares is judged by its
   id on this gateway. An app whose id collides with a local app is renamed
   ``<peer>__<id>``, and an entry names one id or the other; areas, components
   and functions with the same id are merged into one entity (see
   `Entity Merge Behavior`_). A narrowed role reaches the data of a peer's
   entity only as far as the peer's data list that this gateway holds for it;
   its operations and configurations are forwarded once an entry covers the
   address. A static peer needs ``peer_urls`` and
   ``peer_names``; a peer that requires authentication needs ``forward_auth`` or
   ``peer_auth_header`` as above.

.. note::

   ``X-Client-Id`` is always forwarded, and is not governed by
   ``forward_auth``. It names the caller rather than granting it anything:
   a lock on a peer-owned entity is held on the peer and judged there, so a
   forwarded request that arrived without the name would be a different
   caller than the one holding the lock. Authority still travels only in
   ``Authorization``, which is forwarded when the deployment says the peer
   is trusted with it.

Secure Aggregation (TLS + Auth)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Production deployment with TLS enforcement and auth forwarding:

.. code-block:: yaml

   ros2_medkit_gateway:
     ros__parameters:
       server:
         tls:
           enabled: true
           cert_file: "/etc/ros2_medkit/certs/cert.pem"
           key_file: "/etc/ros2_medkit/certs/key.pem"
       aggregation:
         enabled: true
         forward_auth: true      # All peers share JWT config
         require_tls: true       # Reject any http:// peers
         peer_scheme: "https"    # mDNS-discovered peers use HTTPS
         announce: false         # The aggregating gateway; the others announce
         discover: true
         peer_urls: ["https://gateway-b:8080"]
         peer_names: ["subsystem_b"]

.. _aggregation-entity-merge:

Entity Merge Behavior
---------------------

When aggregation is enabled, entities from peers are merged with local entities:

- **Areas, Functions, and Components**: Merged by ID. If both local and remote
  have the same ID, they become one entity. Areas and Functions represent logical
  groupings that span hosts. Components represent physical hosts or ECUs defined
  in manifests - the same Component across peers is the same physical entity.
  A merged Component's resource collections are answered by the peer; its
  detail, like its Area membership, comes from the merged view, where the local
  declaration's Area wins and an empty one takes the peer's.

- **Apps**: Prefixed on collision. If a remote App has the same ID as a local
  one, the remote App's ID is prefixed with ``peername__`` (double underscore).
  For example, App ``camera_driver`` from peer ``arm`` becomes
  ``arm__camera_driver``, and a Function host of that peer that names it does
  too. A prefixed entity's name is prefixed the same way (``arm__Camera
  driver``) and cut to 512 bytes. Apps represent individual ROS 2 nodes with unique behavior. The
  aggregator does not filter a peer's Apps again: the peer applied its own
  ``filter_internal_nodes``.

- **An ID held by another type**: A peer Area or Function merges with a
  local entity of its own type when one shares its ID, whatever else holds that
  ID. Only when none does is it prefixed for an entity of another type: a
  peer Area ``camera_driver`` next to a local App ``camera_driver`` (and no
  local Area by that ID) is served as Area ``arm__camera_driver``, so requests
  for the local App stay local. A peer Component whose ID a local Component
  shares is merged only when no entity of another type shares the ID too;
  otherwise it is prefixed. A peer App is prefixed on any collision. The entity
  of another type can also be one the same peer contributes: a peer that
  declares both Area ``cell`` and Component ``cell`` is served as Area ``cell``
  and Component ``arm__cell``, merged in that order (Areas, Components, Apps,
  Functions), because routing is keyed by ID alone and two entities under one
  ID would share one route. References the peer's entities make to a prefixed
  entity (an Area, a parent, a host, a dependency) name the prefixed ID. A
  reference to an ID the peer never declared is removed: a peer Function
  hosting ``admin``, when the peer serves no App or Component ``admin``, would
  otherwise group the local App ``admin``.

- **Which peer keeps the bare ID**: When two peers declare an App under the
  same ID, or an Area, Component, App or Function under an ID the other
  declares as another type, the peer configured first keeps the bare ID and the
  later one is served as ``peername__id``. The order is the one of the peer
  list (static peers in ``aggregation.peer_urls`` order, discovered peers after
  them in the order they were first added), never the order in which peers
  answered a refresh: every entity is served under the ID, bare or prefixed,
  that a merge in that order gives it, and a peer Component that merges into the
  Component holding its ID in that order still does. A discovered peer keeps its
  place, by name, for as long as the gateway runs and its name holds one of the
  ``aggregation.max_discovered_peer_slots`` slots: one removed by
  ``aggregation.discovered_peer_expiry_ms`` or by an mDNS goodbye takes the same
  place when it announces itself again, and with it the IDs it held. A peer that
  is unreachable or could not be read in full is replayed from its retained
  declaration and keeps its IDs for as long as that declaration is retained.
  While the peer is unreachable, a request for one of its entities is not
  forwarded to it and never reaches the other peer's entity. Its Apps and
  Components answer ``504``, but for their lifecycle status, which reads
  ``notReady``. Its Areas and Functions answer their detail and structure from
  the declaration, and the collections their members serve through those members
  while one of them can be reached (``504`` when none can); the collections they
  hold themselves and every write answer ``504`` (see :ref:`Peer Refresh
  Completeness <aggregation-peer-refresh-completeness>`). A leaf Component a
  live peer also declares as a Component is merged, not prefixed, and stays
  routed to the live peer. An entity a peer only discovers at runtime is not
  retained, so while that peer is silent or could not be read in full its ID is
  free and another peer's entity can take it: the ID of a runtime entity can
  change on such a refresh.

- **Upgrading**: The IDs of entities that are already aggregated can change
  with the rules above. A peer Area, Component or Function whose ID another
  type holds, locally or in the same peer's declaration, is now served as
  ``peername__id``; before, only Apps were. In runtime discovery a node whose
  name equals the first segment of its namespace (node ``/camera/camera``)
  gives an App and a Function with the same ID, and the peer's Function is
  served as ``peername__camera`` while its App keeps ``camera``. A client
  that kept the old ID gets ``400`` with ``Invalid entity type for route`` on
  the entity's detail and resource routes, because the bare ID still names an
  entity of another type here, and ``404`` on its relationship collections
  (``subareas``, ``components`` and ``contains`` of an Area,
  ``subcomponents``, ``hosts`` and ``depends-on`` of a Component, ``hosts`` of
  a Function), which look the ID up only among entities of their own type.
  Each rename is logged once as ``Entity ID collision: ... prefixed to ...``;
  list those lines after the upgrade to find the IDs that moved.

- **A prefixed ID that is taken, or too long**: The prefixed ID must be free of
  every ID already served, whatever its type, of every ID the peer itself
  declares, and of every ID generated for another entity, whatever its type,
  and it must be a valid entity ID: only ``A-Z``, ``a-z``, ``0-9``, ``_`` and
  ``-``, and at most 256 characters, so a peer ID of 250 characters cannot be
  prefixed by a peer name of 5 or more. When it is not, the remote entity is
  not served, a warning names it, and the peer's references to it (an Area, a
  parent, a host, a dependency, a Component an App is located on) are removed
  rather than left to name the local entity that shares its ID. An ID
  generated by prefixing is never merged into: a peer entity declared under
  one is another entity and is prefixed in turn. A peer Area and a peer
  Component that both collide as ``cell`` are therefore not both served as
  ``arm__cell``: the Area, merged first, is, and the Component is left out.
  A static peer name is checked against the character rule at startup but not
  refused: one that breaks it (``arm.controller``, ``Arm 1``) is logged as a
  warning and the gateway starts, but every colliding entity of that peer is
  left out, because its prefixed ID is not a valid entity ID.

Requests for remote entities are transparently forwarded to the owning peer.
The routing table maps entity IDs to peer names, and the merge records each
entry on the entity the peer contributed. A request reads it off the entity it
looked up, so a local entity never takes the route of a peer entity that
shares its ID, and the route always belongs to the same refresh as the entity.
A prefixed entity is forwarded under the ID its peer knows it by (on a nested
route such as ``/areas/{parent}/subareas/{child}`` it is the child's ID that is
translated; the parent segment is sent as served), and the
discovery responses that come back (its detail, its relationship collections)
are rewritten to the IDs this gateway serves: the entity's own ID and its name
(``arm__Camera driver``, as the listings show it), its self, resource and
relationship links, and the related entities' IDs. Each entity such a response
describes is attributed as this gateway attributes it: its ``x-medkit.source``
and ``x-medkit.contributors`` are the merged entity's, the values the listings
and the retained declaration serve, not the peer's own, which call the peer
``"local"``. The detail carries both; a relationship item keeps the fields the
peer's route gives it. A response whose rewrite
would add more than 10 MB to it - one naming a renamed entity in far more
objects than its own size accounts for - is refused with ``502``. A reference to a peer
entity that is not served (see the taken prefixed ID above), or to an ID the
peer never declared, is removed from the response, because by the peer's ID it
would name the local entity that holds that ID here. A forwarded detail has to
describe the entity asked for: one naming another ``id``, or another ``type``
(a ``type`` that is not a string included), is refused with ``502``. Every
refusal of an answer the peer did send - such a detail, a discovery response
nested past 64 levels or holding more than 1,000,000 values, a rewrite past
10 MB - is ``502`` ``vendor-error`` with ``vendor_code``
``x-medkit-peer-invalid-response``: the peer answered, and a retry gets the
same answer. ``x-medkit-peer-unavailable`` means nothing answered. A detail
that names no ``type`` is of the type its route asked for, and its ``id`` and
``name`` are rewritten as that type's.

The answers of the resource routes - data, operations, configurations, faults,
logs, triggers, cyclic subscriptions, scripts - under any method and status,
errors included, are rewritten the same way in the SOVD envelope fields that
name an entity, chosen by the route: ``observed_resource`` and
``event_source`` of a trigger or a subscription, ``href`` and ``_links`` of a
script, ``bulk_data_uri`` of a fault's rosbag snapshot, ``x-medkit.entity_id``
(of an operation detail's ``item`` too), the member IDs
(``x-medkit.member_ids``, ``x-medkit.source`` and ``x-medkit.source_app`` of a
configuration, the member half of a configuration id, also as a value echoes
it, ``source_ids``, and the
``aggregation_sources`` of a data, log or fault list other than node FQNs) and the IDs
of an error's ``parameters``
(``entity_id``, ``app_id``, ``component_id``, ``area_id``, ``function_id``,
``member_id``, ``member_ids``, ``source_app``, and the echo of a refused
``resource``). A payload is not read: a data value, a parameter value, an
execution's parameters and result, or any other key of a plugin's answer. The
full list is in the aggregation design document. ``POST /apps/arm__camera/triggers`` answers with
``event_source: /api/v1/apps/arm__camera/triggers/<id>/events``, not the
peer's ``/api/v1/apps/camera/...``. The ``resource`` a trigger or a cyclic
subscription is created with is translated the other way: a client names the
entity by the ID served here (``/api/v1/apps/arm__camera/faults``), and the
peer receives its own (``/api/v1/apps/camera/faults``). A resource answer
nested past 64 levels or holding more than 1,000,000 values, such as a read of
a large image topic, has the same envelope fields translated in its text, and
its payload is passed on as the peer sent it.

The ``Location`` header of any forwarded answer - an async
execution, a lock, a created resource - is translated the same way, whether the
entity was forwarded whole or a member was reached through a grouping entity
(below): ``POST /apps/arm__camera/operations/calibrate/executions`` comes back
with ``Location: /api/v1/apps/arm__camera/...``, not the peer's
``/api/v1/apps/camera/...``, which names the local ``camera`` here. An entity
link or ``Location`` the peer wrote absolute on its own base URL
(``http://<peer>/api/v1/...``, the scheme, host and port of its entry in
``peer_urls``) comes back as that path on this gateway, whether its ID was
renamed or not, so it resolves through this gateway and never names the peer's
address; an absolute URL on any other host or port, and a link that is not an
entity URI, is left as the peer sent it. An ID the peer percent-encoded
(``camera%5Fdriver``) is read, and passed on, decoded. A
``Location`` naming an entity this gateway does not serve is removed.

An entity that draws its resources from members - an Area, a merged Function, a
hierarchical parent Component - is deliberately absent from that table, because
its members can sit on different gateways and routing it whole would discard
every member the other contributors hold. A request that names one member is
routed instead: it is re-addressed to that member's own entity route on the
gateway that owns it, so

.. code-block:: text

   POST /api/v1/functions/vehicle_health/operations/peer_calibration:calibrate/executions

becomes, on the peer that runs ``peer_calibration``,

.. code-block:: text

   POST /api/v1/apps/peer_calibration/operations/calibrate/executions

The same routing applies to a single ``/data`` item and to a single
``/configurations`` parameter. A configuration id is ``<app_id>:<param_name>``,
and on the owning gateway the parameter is addressed by its bare name, so

.. code-block:: text

   PUT /api/v1/functions/vehicle_health/configurations/peer_calibration:calibration_offset

becomes

.. code-block:: text

   PUT /api/v1/apps/peer_calibration/configurations/calibration_offset

A member half is recognised when the text before the first colon names a member
of the addressed entity, so the qualified form works on an aggregating entity
whose members are all owned by peers - a parent gateway that runs no ROS node of
its own - and on one that runs a single node beside peer-owned members. Neither
shape changes the ids the entity's listing offers.

The items a peer lists for such an entity name their member by the peer's id,
and the listing here names it by the id served here: a peer's
``calibration:calibration_offset``, for a peer App ``calibration`` served here as
``peer_a__calibration`` because a local App has that id, is listed as
``peer_a__calibration:calibration_offset`` (and its ``x-medkit.source`` as
``peer_a__calibration``), so a ``PUT`` to it reaches the peer and not the local
App. The same holds for the member half of a ``/data`` or ``/operations`` id and
for ``x-medkit.member_ids``. An item of a member this gateway does not serve - one
the merge left out, or one the peer never declared - is not listed.

``DELETE /api/v1/{entity_type}/{id}/configurations`` resets the nodes this
gateway runs. A member another gateway runs is not reset by it, and the response
says so: ``207`` instead of ``204``, with that member named and the gateway that
owns it named with it.

Reachability is answered before anything is forwarded, so a member whose gateway
is silent gets ``504 not-responding`` rather than a ``502`` from a failed
connection. A member this gateway owns is served here, unchanged.

See :doc:`../design/ros2_medkit_gateway/aggregation` for detailed merge logic
and architecture diagrams.

.. _aggregation-health-partial:

Health and Partial Results
--------------------------

At startup the gateway serves its local entities from the first request on and
reads its peers right after, in the first refresh its executor runs: the
constructor does not wait for them, so SIGINT or SIGTERM during startup is not
held up by a slow peer. A refresh first checks the ``/health`` of every peer,
then reads the entities of each healthy one:

- ``/health`` lists a peer as ``offline`` until a health check of it passes,
  and as ``online`` while its last check passed.
- A peer's entities answer ``404`` until a refresh that read the peer
  completely has finished. One read of a peer takes up to
  ``aggregation.fetch_deadline_ms`` plus
  ``aggregation.fetch_deadline_per_entity_ms`` for each entity it lists.

So while the first read of a peer runs, or while every read of it so far has
failed, ``/health`` lists the peer as ``online`` and its entities answer
``404``.

Entity collection endpoints (``GET /api/v1/areas``, ``/components``, ``/apps``,
``/functions``) serve data from the local entity cache, which is populated
during periodic cache refresh cycles. These endpoints do not perform real-time
fan-out to peers, so they always return successfully with whatever entities
were last cached.

Per-entity resource collection endpoints perform real-time fan-out via
``fan_out_get()`` to collect items from all healthy peers and merge them
into the local response. A peer whose last health check failed is not asked,
and the answer names it as failed. This applies to:

- ``GET /api/v1/{entity_type}/{id}/data``
- ``GET /api/v1/{entity_type}/{id}/operations``
- ``GET /api/v1/{entity_type}/{id}/faults``
- ``GET /api/v1/{entity_type}/{id}/configurations``
- ``GET /api/v1/{entity_type}/{id}/logs``
- ``GET /api/v1/faults`` (global fault list)

The global fault list reaches the whole chain: in A -> B -> C, ``GET
/api/v1/faults`` on A lists the faults of A, B and C. Each gateway adds its own
id to an ``X-Medkit-Fan-Out-Visited`` header on the peer requests and does not
ask a peer whose id is already there. Two gateways that list each other as
peers therefore do not pass the request back and forth. If B cannot reach C,
A's answer is partial and names ``subsystem_b/subsystem_c`` in
``failed_peers``.

A request for a resource a peer owns is forwarded with the same header. A
gateway that finds its own id on it, the id of the peer it would send it to, or
16 ids, does not forward the request and answers ``508`` with ``vendor_code``
``x-medkit-peer-loop``, and its
first such refusal is logged as a warning. That happens only when gateways
aggregate each other, directly or through others (A -> B -> A, A -> B -> C ->
A): each then routes some entities to the other, and the same entities are
reachable through two gateways. That is a configuration error. Aggregate in
one direction only, as in the topologies above. While the cycle stays, a
refresh that reads such an entity's resources from a peer gets the same
``508``; it keeps the entity without them and merges the rest of that peer.

If a peer request fails during fan-out (peer unreachable or non-2xx response),
or a peer is not asked because its last health check failed, the response body
includes:

- ``x-medkit.partial: true`` in the JSON response body
- ``x-medkit.failed_peers`` listing which peers failed

This allows clients to detect degraded responses and take appropriate
action. An individual entity request for a remote entity (e.g.,
``GET /api/v1/apps/{id}``) returns ``502 Bad Gateway`` when the forward to
its peer fails. Once a refresh has found the peer unreachable, its entities
are retained and nothing is forwarded to it (see
:ref:`Peer Refresh Completeness <aggregation-peer-refresh-completeness>`).

.. _aggregation-peer-refresh-completeness:

Peer Refresh Completeness
~~~~~~~~~~~~~~~~~~~~~~~~~

A cache refresh reads a peer over several requests: the four entity lists, the
nested ``subareas`` and ``subcomponents`` collections, the per-entity detail
that carries a Component's relationships and a Function's hosts, and each app's
``operations``. If any of them cannot be read - connection failure, a status
the route has no other meaning for, an oversized body, a body nested more than
64 levels deep or holding more than 1,000,000 values, a refresh keeping more of the
peer than its bounds allow (both in Peer Response Limits), unparsable JSON, a field of the wrong type (a name that is a number, a tag that
is not a string), a detail that describes another entity than the list named
(another ``id``, or a ``type`` other than the collection's), a request still unanswered at ``aggregation.request_deadline_ms``,
a fetch still running at its deadline (``aggregation.fetch_deadline_ms`` plus
``aggregation.fetch_deadline_per_entity_ms`` for each entity the peer lists) -
the refresh for that peer is discarded whole. A partial picture is never published
as a complete one, and the peer's last complete declaration is left in place.

What clients see then depends on the peer's health check:

- Health check fails: the retained declaration is served with
  ``x-medkit.available: false`` (and ``x-medkit.is_online: false`` for Apps),
  because a request addressed there cannot arrive.
- Health check passes: the retained declaration is served unchanged and the
  incomplete refresh is logged at ``WARN``. Availability is untouched - the
  peer can still be reached; this gateway merely failed to read all of it.

The declaration is what the peer declared, nothing more: the entities it serves
with ``x-medkit.source: manifest``, of all four types. An entity the peer
discovered from its ROS graph describes a graph this gateway cannot observe
once the peer is silent, so it leaves until the peer answers again.

The tree shows what is running now. A retained entity stays in it, and is
plainly marked as not reachable everywhere it is served; nothing addressed to
it is forwarded to the silent peer:

- An App carries ``x-medkit.available: false`` and ``x-medkit.is_online:
  false``, a Component ``x-medkit.available: false``. Requests to either answer
  ``504 not-responding``, except their lifecycle status, which answers
  ``{"status": "notReady"}`` from what they declared (a transition still
  answers ``504``).
- An Area or a Function only the silent peer contributes carries
  ``x-medkit.available: false`` too, on its list item and its detail. Its detail
  and its structural routes - an Area's ``subareas``, ``components`` and
  ``contains``, a Function's ``hosts`` - are served here from the retained
  declaration, with 200. The collections it serves from its members -
  ``data``, ``operations``, ``configurations``, ``faults`` and ``logs`` - are
  its members': while one of them can be reached they are served from the
  members, each answering for itself (one behind the silent link with ``504
  not-responding``); when none can, the collection answers ``504
  not-responding``, as the members would. Its ``operations``,
  ``configurations``, ``faults`` and ``logs`` lists hold what this gateway
  serves for its members and what each reachable member another peer serves
  answers on its own route on that peer (``/components/<id>/logs``); an App
  whose Component goes to the same peer is answered for by that Component.
  Such a list is ``partial`` and names the silent peer in ``failed_peers``,
  with any member's peer that did not answer. The collections it holds itself -
  ``triggers``, ``bulk-data`` and a Function's ``cyclic-subscriptions`` - are
  on the silent peer, and every request to them answers ``504
  not-responding``. Only reads are served: a
  write on it (a ``POST``, ``PUT`` or ``DELETE``, such as creating a trigger)
  answers ``504 not-responding``, because what it created here would belong to
  the silent peer, which would not know of it once it answers again.
- An Area or a Function that a live gateway also contributes - this one, or
  another peer - stays available: it is served from the merged view, and only
  the members behind the silent link are marked.
- A Component merged from this gateway and a peer is that peer's to serve, so
  it takes the peer's reachability: ``available: false`` while the peer is
  silent, or while the peer reports it so. When several peers declare the same
  leaf Component, its requests go to the last of them (see the leaf collision
  warning), and it is that peer's account that counts: another peer reporting
  the Component unavailable does not mark it while the peer it is routed to
  serves it. A peer that stops answering yields the Component to the peers that
  still do: its retained declaration keeps it in the contributors, and what it
  declared of it (its Area, tags, description and identity) is still merged, but
  it does not take its requests. A peer that answers its health check but could
  not be read is replayed before a silent one, so an entity both declare is
  routed to the peer that can be reached. A parent Component, which this gateway
  serves from the merged view, stays available.

An Area keeps its place in ``/areas`` (or under its parent's ``subareas``) as
the peer declared it. A Component the peer declared in it is listed under
``/areas/{area_id}/components`` with ``available: false``, and one the peer
discovered at runtime has left, so a retained Area can be empty of Components.

The signal is the peer's reachability as this gateway's refresh decided it from
the peer's health check: the refresh that finds the peer unreachable replays its
declaration marked unavailable and marks every entity routed to it, in the same
cache generation the requests read. Beyond one hop the flag is read back: a
middle gateway reports a grouping its silent leaf declared with ``available:
false``, and the head keeps it, as it does for Apps and Components. The middle
answers that grouping's detail itself, so the head goes on reading the middle
whole while the leaf is down.

A peer that starts answering again is read again on the next refresh, and a
retained declaration is replayed only for a peer that could not be read - so
the live answer replaces the retained one rather than being merged beside it.
``x-medkit.available`` clears on that refresh, and the entities the peer only
discovered at runtime, dropped while it was silent, are merged again with it.
``x-medkit.is_online`` is the peer's own account of an App rather than a
statement about the link, so after a gateway restart it stays ``false`` until
that gateway has relinked its ROS graph.

A configured peer's declaration is retained for as long as the gateway runs. A
peer found over mDNS is removed with its declaration once it has been unhealthy
for ``aggregation.discovered_peer_expiry_ms``, and by an mDNS goodbye.

Two statuses are read rather than treated as failures:

- ``404`` on a nested collection route means the peer runs a gateway version
  that does not expose the route. Those members are omitted, the rest of the
  peer merges normally, and the absent routes are logged once per refresh at
  ``WARN``.
- ``504`` with error code ``not-responding`` on any route hanging off an entity
  - its detail, or one of its nested collections - means the peer holds that id
  and the gateway contributing it has gone quiet, which is the answer an
  aggregating peer gives for an App or Component it is retaining (an Area or a
  Function it retains it serves itself, with ``available: false``). In a chain topology
  this is how the far end reports a dead leaf, so the entity is kept as the
  peer's list named it and marked ``x-medkit.available: false``. A nested
  collection answering that way costs only the members that route carries;
  treated as a failure it would discard the whole peer on every refresh, so one
  unreachable member would freeze this gateway's view of everything that peer
  holds. A ``504`` without ``not-responding`` is not a statement about an entity
  and still discards the refresh.

Availability is also read back off the wire. ``x-medkit.available`` is emitted
only when false, so an absent field means the entity is reachable, and that is
the default this gateway parses it with. It matters most beyond one hop: an App
also carries ``x-medkit.is_online``, but a Component has no second signal, so
without the read-back the head of a three-gateway chain reports a leaf behind a
dead gateway as reachable. Retention never contradicts what a peer said - it
only ever sets ``available`` to false, and it does so when the peer itself
stopped answering, which already covers everything behind it.

Peer Response Limits
~~~~~~~~~~~~~~~~~~~~

The body of a peer's answer is read no further than 10 MB, whatever its
status, on the health check, the entity fetch of a refresh, a forwarded
request and a fan-out. A body past that is an oversized body: the health
check fails, the refresh for that peer is discarded, a forward answers
``502`` and a fan-out names the peer ``too-large``.

The limit covers the body and nothing else. The status line, the header
fields, the chunk-size lines of a chunked body and the trailer fields are read
by cpp-httplib before the limit applies, and they are not bounded: a peer that
does not end them grows this gateway's memory for as long as it keeps sending.
The SSE relay of a peer's event stream is not covered either: it reads the
stream with its own client and no total limit, holds at most 1 MB of an event
that has not ended, and drops the connection past that.

A body is also judged on its text before it is parsed, because a parsed body
costs many times its text: a list of three million empty objects, 9 MB, came to
some 0.6 GB. A body nested more than 64 levels deep, or holding more than
1,000,000 values - array elements and object members, counted at every level -
is refused unparsed, the same as an oversized one: a health answer of that
shape is a failed health check, even with status ``200``. That is 1000 entities of
1000 values each, far above anything a gateway serves: the largest item of a
gateway serving the demo nodes holds about 160 values, its largest answer about
3000. The relayed events of a peer's fault stream are judged the same way, and
one past either bound is dropped with a warning.

A refresh also bounds what it keeps of one peer across all of its requests,
because each answer is bounded on its own but a refresh makes requests per
entity: 1000 Apps answering 100000 operations each stay inside every bound
above and would keep some 100 million records. One App may report at most
1000 operations and 1000 data items naming a topic (so at most 1000 topics it
publishes and 1000 it subscribes to), one Component or Function at most 1000
dependencies, each kept once (a Function's hosts are kept once each too), and one refresh keeps at most 250,000
records of one peer - entities, operations, topics, and the entries of the
lists entities carry (tags, hosts, dependencies, identity fields) - holding at
most 16 MiB of text. Each record is counted before it is kept. Past any of
these the refresh for that peer is discarded whole, like an oversized answer:
it is logged at ``WARN`` as a failed fetch naming the bound, and the peer's last
complete declaration stays. A gateway serving the demo nodes reports 16
entities, 3 operations and 33 topics in under 1 kB of text; a peer of 245 Apps
with 1000 operations each, just inside the record bound, took this gateway to
about 200 MB, and one Component carrying a 9 MB description to about 210 MB.

One request to a peer, the health check included, runs for at most
``aggregation.request_deadline_ms`` (see Core Parameters) however steadily the
peer sends - a TLS handshake sent a byte at a time included - from the moment
the peer's host name has resolved. Resolving takes
at most the connect budget (``aggregation.timeout_ms``, capped at 1 s for the
connect), because this gateway resolves the name itself with that bound: left
to the HTTP client, a resolver that did not answer held a call, anything
stopping it and shutdown for as long as the system resolver retried, ten
seconds and more. The SSE relay is the exception to the deadline, since a
stream has no last byte; it resolves the name within its own 5 s connect
budget.

.. _aggregation-breaking-changes:

Breaking Changes (Entity Model Simplification)
-----------------------------------------------

.. warning::

   These changes affect **all discovery modes**, not just aggregation.
   Users running in ``runtime_only`` mode without aggregation enabled will
   see different API responses after upgrading.

The entity model has been aligned with the SOVD specification (ISO 17978).
Synthetic/heuristic Area and Component creation from ROS 2 namespaces has
been removed. The following behavioral changes apply:

**API response changes:**

- ``GET /api/v1/components`` now returns a **single host-level Component**
  (from ``HostInfoProvider``) instead of one synthetic Component per ROS 2
  namespace.
- ``GET /api/v1/areas`` now returns an **empty list** in runtime-only mode
  (was namespace-based). Areas come from manifest only.
- ``GET /api/v1/functions`` is now **populated** in runtime-only mode (was
  always empty). Each ROS 2 namespace becomes a Function entity, controlled
  by the ``create_functions_from_namespaces`` parameter (default: ``true``).
- **Apps** are still created from ROS 2 nodes with ``source: "heuristic"``.

**Removed configuration parameters (8 total):**

The following parameters no longer exist. The gateway will log a warning
and ignore them if present in config.

From ``discovery.runtime``:

- ``create_synthetic_areas``
- ``create_synthetic_components``
- ``grouping_strategy``
- ``synthetic_component_name_pattern``
- ``topic_only_policy``
- ``min_topics_for_component``

From ``discovery.merge_pipeline.gap_fill``:

- ``allow_heuristic_areas``
- ``allow_heuristic_components``

**Cross-layer impact:**

The entity model change affects consumers beyond the gateway REST API:

- **Web UI** (``ros2_medkit_web_ui``): The ``ComponentWithOperations`` type
  has stale ``area``, ``namespace``, and ``fqn`` fields that assumed
  per-namespace Components. These fields are empty or absent for the single
  host-level Component.
- **Foxglove extension** (``ros2_medkit_foxglove_extension``): The
  ``EntityBrowserPanel`` loads Areas first to build the entity tree. In
  runtime-only mode, the Areas list is now empty, so the panel shows no
  top-level grouping until a manifest is provided.
- **MCP server** (``ros2_medkit_mcp``): Clients that reference synthetic
  Component IDs (e.g., ``powertrain_engine_component``) will receive 404
  errors. Update tool calls to use the single host-level Component ID or
  switch to Apps/Functions.

**Migration path:**

- If you relied on per-namespace Components, switch to ``hybrid`` or
  ``manifest_only`` mode and declare Components explicitly in a manifest.
- If you relied on namespace-based Areas, declare them in a manifest.
- Namespace grouping is now handled by Function entities instead of Areas
  and Components.
