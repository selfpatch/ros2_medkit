Configuring Authentication
==========================

This tutorial shows how to enable JWT-based authentication with
Role-Based Access Control (RBAC) in ros2_medkit_gateway.

.. contents:: Table of Contents
   :local:
   :depth: 2

Overview
--------

By default, the gateway runs without authentication for easy development.
For production deployments, you should enable authentication to:

- Control who can access the API
- Limit write operations to authorized users
- Attribute API requests to verified callers when request auditing is enabled

Gateway Request Auditing
------------------------

Request auditing is independent of authentication and is off by default.
To enable it, add these parameters under the gateway node's
``ros__parameters`` in its YAML file and restart the gateway:

.. code-block:: yaml

   audit:
     enabled: true
     record_for: write
     exclude_paths: ["/api/v1/health", "/api/v1/docs", "/api/v1/**/docs"]

``record_for`` accepts ``none``, ``write`` (the default, covering POST, PUT, PATCH
and DELETE), and ``all``. Exclusions match the request path exactly or with
``*`` for one path segment and ``**`` across segments. The default exclusion
list is empty. Exclusions and audit modes have no effect on access control.

The ``request_audit`` ROS logger emits one JSON entry at INFO for each selected
response. Entries include the method, path and final HTTP status, including
rejections. The ``response_time_unix_ms`` field stores milliseconds since the
Unix epoch at response time, so fault codes and timestamps can correlate gateway
events with fault-manager transitions even when the background writer is delayed.
Entries include the subject (``sub``) and role when an access token verifies the
caller. The OAuth authorize, refresh, and revoke entries omit these fields
because those operations authenticate via client credentials. Handlers and plugins
can read verified bearer identities through their request's ``caller()`` accessor.
Entries omit headers, query strings and request bodies. Fault clears include
``cleared_fault_codes`` for clears confirmed by the fault service and any
``auto_cleared_codes`` reported by the fault service or plugin provider.

The background writer queues up to 1024 entries and has an 8 MiB retained
entry-memory budget by default, including the entry being written. If either
limit would be exceeded, the writer drops the entire new entry, including
any fault cascade. The HTTP response is unaffected.

The full ``GET /api/v1/health`` response includes live ``x-medkit-audit``
statistics when auditing is enabled and ``record_for`` is ``write`` or ``all``.
The ``dropped`` counter tracks losses the gateway observes since startup.
Requests excluded by audit mode or path leave the counter unchanged.
If the gateway fails to evaluate a filter, prepare an entry, or enqueue it,
only ``dropped`` increases. This includes drops due to queue or size limits.
If the sink rejects an entry or throws an exception, the counter increments
and ``healthy`` changes from true to false until restart. The default sink
rejects each selected entry when the ``request_audit`` ROS logger filters INFO.
Once it hands an entry to ROS, the gateway cannot detect a later output
failure, such as a failed write to stderr.

The gateway applies the health route's authorization policy when serving
these statistics. Anonymous requests to an explicitly public health route
receive the reduced health representation, including the headers derived
from it for HEAD. At shutdown the writer drains the queue and reports any
observed losses through the ``rest_server`` logger.

Environment Variables
---------------------

The gateway node reads three environment variables when it loads its
parameters, so the rule is the same however it is started (``ros2 run``, any
launch file, a container). The environment wins over the params file and over
``-p`` arguments.
A wrongly typed ``auth.*`` value in a params file still stops the gateway at
start, even when an environment variable would replace it.

.. list-table::
   :widths: 28 72
   :header-rows: 1

   * - Variable
     - Effect
   * - ``MEDKIT_JWT_SECRET``
     - A non-empty value turns authentication on, sets ``require_auth_for`` to
       ``all`` and is the signing secret. Set but empty, the gateway refuses to
       start (exit code 1): a blank value is usually a failed interpolation, and
       starting open under it is the outcome the variable exists to prevent.
       With ``auth.jwt_algorithm`` ``RS256`` it is refused at startup, because
       the variable carries a shared secret and RS256 wants a key file path.
   * - ``MEDKIT_CLIENTS``
     - Replaces ``auth.clients``. Comma-separated ``id:secret:role`` entries;
       surrounding spaces and tabs are trimmed. The id ends at the first colon
       and the role starts after the last, so a secret may contain colons. A
       repeated id keeps the first entry and logs a warning. A malformed entry
       is dropped and reported by its position, never by its text. An empty
       value means no clients and logs a warning; a value of which every entry
       was refused stops the gateway. Ignored with a warning unless
       ``MEDKIT_JWT_SECRET`` is set and non-empty.
   * - ``MEDKIT_AUTH_DISABLED``
     - Exactly ``1`` turns authentication off, over the params file and over
       ``MEDKIT_JWT_SECRET``. It also opts out of protected mode (below), so a
       container can be opened with this one variable. Any other value has no
       effect.

``ros2 param get`` reports what the gateway enforces: ``auth.enabled`` and
``auth.require_auth_for`` hold the effective values (``none`` while
authentication is off). No secret is readable: ``auth.jwt_secret`` reads
``<from MEDKIT_JWT_SECRET>``, ``<set at start>`` or empty, each
``auth.clients`` entry reads ``<id>:<sentinel>:<role>``, and
``aggregation.peer_auth_header`` reads ``<set at start>`` or empty. With
authentication on, a client secret equal to one of these placeholders stops the
gateway, so a ``ros2 param dump`` reused as a params file never registers a
known secret; with it off no client is registered. The
auth configuration is built once at start, so ``ros2 param set``, ``ros2 param load``
and atomic batches touching ``auth.*`` or ``aggregation.peer_auth_header`` are
refused; restart the gateway with the new configuration.

Plugin config (``plugins.<name>.<key>``) is read at start and is not served as
parameters, so a plugin password never reaches ``ros2 param get`` or
``/parameter_events``.

Where a secret is safe:

- The environment variable (``MEDKIT_JWT_SECRET``, ``MEDKIT_CLIENTS``) keeps the
  secret out of params files and out of the process list. The same user and
  root can still read it from ``/proc/<pid>/environ``, and child processes
  inherit it.
- A params file that holds a secret must be readable only by the gateway's user.
- A value given with ``-p`` on the command line is visible to every local user
  in the process list.

Protected Mode
--------------

A gateway that answers every request anonymously (authentication off, or on with
``auth.require_auth_for`` ``none``) serves only the local machine. With such a
``server.host`` that is not a loopback address (``0.0.0.0``, ``::``, a
concrete address or a host name other than ``localhost``), the gateway exits
with status 1 and a message that names the address. ``localhost`` counts as
loopback by its name, as RFC 6761 reserves it; the gateway binds what the
resolver returns for it. The decision uses the authentication in force after the
environment is applied: ``MEDKIT_JWT_SECRET`` counts as on (and forces
``require_auth_for`` ``all``), whatever ``auth.enabled`` says. ``write`` and
``all`` count as authentication, in any letter case; ``write`` binds the
network and leaves reads anonymous, ``none`` leaves everything open and does
not count. The ways out are

- turn authentication on (``MEDKIT_JWT_SECRET`` and ``MEDKIT_CLIENTS``, or the
  ``auth.*`` parameters with ``require_auth_for`` ``write`` or ``all``);
- bind a loopback address (``server.host: 127.0.0.1``);
- opt out with ``server.allow_unauthenticated_remote: true``, the launch
  argument ``allow_unauthenticated_remote:=true``, or ``MEDKIT_AUTH_DISABLED=1``.
  The gateway then logs a warning that it is reachable without authentication.
  A launch argument that is set wins over the config file, ``false`` included: with
  ``allow_unauthenticated_remote:=false`` a file that says ``true`` no longer opens it.

A gateway that cannot bind its address (the address:port is held by a live
process, an address the machine does not own, a name that does not resolve) also
exits with status 1, naming the host, the port and the reason. An address the
machine does not own is refused unless the kernel allows non-local binds
(``net.ipv4.ip_nonlocal_bind``, ``net.ipv6.ip_nonlocal_bind``).

See :ref:`protected-mode` for the parameter.

Authentication Modes
--------------------

The gateway supports three authentication modes via the ``require_auth_for`` parameter:

.. list-table::
   :widths: 20 80
   :header-rows: 1

   * - Mode
     - Description
   * - ``none``
     - No authentication required. Auth endpoints still available for token management.
   * - ``write``
     - Authentication required for POST, PUT, DELETE operations. GET is open. **(Recommended for development)**
   * - ``all``
     - All endpoints require authentication. **(Recommended for production)**

A route can be answered without a token in any mode by listing it in
``auth.public_routes`` as ``"METHOD /path"``, for example
``["GET /api/v1/health"]`` for a liveness probe on a gateway set to ``all``.
The method is case-insensitive and the path is matched exactly. Empty and ASCII-whitespace-only entries are stripped, a malformed entry stops the gateway at start, and the
list is read at start. See :ref:`public-routes`.

Roles and Permissions
---------------------

Roles are cumulative: each one may do everything the row above it may do, plus
its own column. There is no inheritance in the stored table - the gateway
expands each route's declared role upward when it builds the table - but the
effect for a caller is the ladder below.

.. list-table::
   :widths: 18 14 14 14 20 20
   :header-rows: 1

   * - Role
     - Read (GET)
     - Data (PUT)
     - Operations, faults, locks, subscriptions, triggers, bulk-data,
       script runs, start/restart
     - Configurations, log configuration, script upload/delete, updates,
       shutdown
     - Plugin-served routes
   * - ``viewer``
     - ✅
     - ❌
     - ❌
     - ❌
     - ❌
   * - ``operator``
     - ✅
     - ✅
     - ✅
     - ❌
     - ❌
   * - ``configurator``
     - ✅
     - ✅
     - ✅
     - ✅
     - ❌
   * - ``admin``
     - ✅
     - ✅
     - ✅
     - ✅
     - ✅

Clearing faults is ``operator``, not ``admin`` - it is a runtime action, not a
change to how the system is configured. Tearing an entity down
(``PUT /{entity}/status/shutdown`` and ``force-shutdown``) is ``configurator``,
while bringing one up or restarting it is ``operator``.

.. _role-lists:

Narrowing a role with lists
~~~~~~~~~~~~~~~~~~~~~~~~~~~

The table above is the ceiling. Three roles, ``viewer``, ``operator`` and
``configurator``, can be narrowed with one list per HTTP method:
``auth.roles.<role>.<METHOD>`` for ``GET``, ``POST``, ``PUT`` and ``DELETE``.
A list can only take access away. ``admin`` takes no list and is never
subject to them.

.. code-block:: yaml

   auth:
     enabled: true
     require_auth_for: "all"
     roles:
       viewer:
         GET: ["/faults"]              # the global fault list, nothing else
       operator:
         GET: ["/**/operations"]       # plus operations on every entity
         POST: ["/**/operations"]      # start them
         PUT: [""]                     # no data writes
         DELETE: [""]                  # no execution cleanup

Rules:

* A list that is absent, or ``["/**"]``, allows everything the role's level
  allows. ``[""]`` (how a ROS 2 YAML file writes an empty sequence) adds no
  entries: for that method the role keeps only what a weaker role is allowed
  (see the rule on stronger and weaker roles below), which for ``viewer`` is
  nothing.
* An entry is an address relative to ``/api/v1``. ``/faults`` is the global
  fault list and ``/faults/stream``. ``/**/data`` and ``/*/*/data`` mean the
  same: the ``data`` family of every area, component, app and function, the
  collection and everything under it. A family entry does not open the entity
  itself (``/apps/x``), the entity lists (``/apps``) or other families.
  ``/**/docs`` opens ``GET <entity>/docs`` for every entity. A request for
  ``<address>/docs`` is allowed whenever ``GET <address>`` is.
* An entry can name entities. The first segment is the type (``areas``,
  ``components``, ``apps``, ``functions`` or ``*`` for any), the second an id
  pattern in which ``*`` matches any run of characters. ``/apps/diagnostics``
  is a whole entity. ``/apps/diagnostics/operations`` is one family of it.
  ``/apps/*`` is every app and also the app list. ``/components/engine*`` is
  every component whose id starts with ``engine``. An id holds letters,
  digits, ``_``, ``-`` and ``*``.
* Families a list can name, called the landed families: ``data``,
  ``data-categories``, ``data-groups``, ``operations``, ``configurations``,
  ``faults``, ``logs``, ``status``, ``docs``, the relations ``components``,
  ``subareas``, ``contains``, ``subcomponents``, ``hosts``, ``depends-on``,
  ``is-located-on`` and ``belongs-to``, and the global ``/faults``. Every other
  family is closed to role lists, for example ``bulk-data``, ``triggers``,
  ``locks``, ``scripts`` and ``/updates``: an entry that names one stops the
  gateway at start.
* An entry can name one resource after a family or after ``/faults``:
  ``/apps/battery_monitor/data/battery_state``, ``/areas/navigation/faults/*``,
  ``/apps/diagnostics/status/restart``, ``/faults/stream``. The resource id is
  matched whole, and ``*`` in it matches any run of characters, ``/`` included:
  ``data/battery`` does not open the topic ``battery/cell/voltage``, and
  ``data/battery*`` opens both. ``*`` is the only special character, so ``.``,
  ``+`` and ``(`` in a parameter name stand for themselves. A resource ID with a
  ``/`` in it is accepted only where the route takes several segments (a topic,
  an operation, the last segment of a parameter name); on a single-segment
  position such as a fault code the entry can never match and ends the process
  at start. A resource name
  that holds ``*`` cannot be granted on its own. The leading ``/`` of a topic
  is left out of the entry (``/apps/x/data/battery``, not ``data//battery``);
  an id is compared without a leading or trailing ``/``, so ``battery``,
  ``/battery`` and ``%2Fbattery`` are one address. An id with a member prefix
  on an aggregated address (``/components/c/data/app:battery``) is matched on that address with the member
  prefix as written and the topic after it compared like a bare id, so
  ``app:battery``, ``app:/battery`` and ``app:%2Fbattery`` are one address.
* A resource entry covers the resource and its sub-routes: a ``POST`` entry on
  ``/apps/x/operations/calibrate`` opens ``.../calibrate/executions``, and the
  ``GET`` and ``DELETE`` entries open ``.../executions/<id>``. On its own it
  does not open the collection list (``/apps/x/data``), the entity
  (``/apps/x``) or the entity list (``/apps``): each needs an entry of its own.
  With ``auth.hide_inaccessible`` a ``GET`` entry on a resource of ``data``,
  ``operations``, ``configurations`` or ``faults`` opens all three as the way to
  it, and the lists show only what the role may read (see :ref:`role-view`).
  Either way a list never shows a resource the role was not given. Literal
  sub-routes are resources:
  ``status/restart`` and ``logs/configuration`` can be granted alone, and a
  ``PUT`` entry on ``/apps/x/status/restart`` does not open ``status/shutdown``.
  An entry that no route of its method can match at the role's level ends the
  process at start, for example a ``GET`` entry on ``status/restart``.
* Granting a route with side effects grants it for that resource: a ``POST``
  entry on an operation lets the role start it, a ``DELETE`` entry on faults
  clears them.
* Order and repetition do not matter.
* A stronger role is allowed wherever a weaker role is, plus what its own lists
  add. A weaker role gains nothing from a stronger role's entries. A stronger
  role left at its defaults keeps everything its level allows while a weaker
  one is narrowed. What a weaker role contributes is what it can actually do:
  ``viewer`` has no ``POST`` route, so its ``POST`` list gives ``operator``
  nothing.
* A whole-entity entry covers the entity, its families listed above, and every
  entity below it: an area covers its sub-areas and components, a component
  covers its sub-components and apps. The gateway walks up from the requested
  entity through its area, its component and its parent component on each
  request, so an entity that appears later is covered from its first request.
  A parent that is not a known entity grants nothing, and a loop in the parents
  ends the walk. A function does not cover the apps it hosts. A family entry
  covers that family of the matching entities only, not the entities below.
* Aggregated addresses are addresses of their own. A parameter, operation or
  topic granted on an app is not granted through that app's component, area or
  function, with or without the ``<app>:`` prefix of the id, until an entry
  covers that address.
* On a component, area or function an item of ``data``, ``operations`` or
  ``configurations`` can be named ``<member>:<item>``. The ID is split where the
  family's handler splits it: in ``configurations`` at the first ``:`` after a
  member other than the entity itself, in ``data`` and ``operations`` at the
  first ``:`` on an area, a function or a component that hosts an app. An entry
  on that address without a member half
  (``/components/rig/configurations/gain``) is compared with the item half: it
  covers the bare ``gain`` and ``<member>:gain`` for every member of the entity.
  An entry with a member half (``/components/rig/configurations/app_one:gain``)
  is compared with the whole ID and covers that member's item only, not the bare
  ID. A ``*`` in the member half selects every member it matches: ``*:gain``
  covers ``<member>:gain`` for every member. An ID that is not split is one
  name: on the component ``rig`` the ID ``rig:gain`` is a parameter of that name,
  covered by ``rig:gain`` and not by ``gain``.
* Data is bound to the entity for a narrowed role. ``GET`` and ``PUT`` on
  ``/<entity>/data/<id>`` serve only a topic that is in the data list of the
  entity of the route's type (an app and a component can share an id), whatever the topic's spelling (leading ``/``, ``%2F``). Any other topic
  answers 404 ``x-medkit-ros2-topic-unavailable``, before the request is
  forwarded to a peer. Without this a granted app would be a door to every
  topic on the graph. In ``manifest_only`` discovery an entity's data list is
  empty, so a narrowed role reads no data there; use ``hybrid``. A role at its default lists, and a gateway with
  authentication off, are not bound. A plugin entity's provider decides what
  its entity serves.
* A write needs read. A ``POST``, ``PUT`` or ``DELETE`` list may not reach a
  route that the role's ``GET`` lists do not grant, and the default ``["/**"]``
  is not exempt: with a narrowed ``GET`` and an untouched ``PUT`` the role would
  keep every ``PUT`` its level allows. Set such a list to ``[""]`` or narrow it.
  At start the gateway compares entries without seeing the entity tree, so a
  whole-entity ``GET`` entry on an area or a component is taken to possibly
  cover any entity below it. On each request a narrowed role's write is allowed
  only on an address its ``GET`` grants cover at that moment.
* A narrowed role is refused on every address of that method that no entry
  covers, whatever the route would have answered, and before the request body
  is read. The refusal is HTTP 403 with the OAuth2 body ``insufficient_scope``.
* Always allowed, whatever the lists say: ``/``, ``/health``, ``/version-info``,
  the main ``/docs`` and ``/auth/*``. ``HEAD``, ``PATCH`` and ``OPTIONS``
  requests are not touched by lists.
* Lists need every request to be authenticated: ``auth.enabled`` true and
  ``require_auth_for: "all"`` in force. The environment is taken into account,
  so ``MEDKIT_JWT_SECRET`` forcing ``all`` over a ``write`` parameter starts.
  With a narrowed list ``auth.public_routes`` may name only ``/``, ``/health``
  and ``/version-info``, each with or without the one trailing ``/`` the router
  accepts (``GET /api/v1/health/``), not their ``/docs`` addresses
  (``GET /api/v1//docs``, ``GET /api/v1/health/docs``); ``GET /api/v1/health``
  for a container probe is the intended case.
* No entry can grant a family closed to role lists, such as cyclic
  subscriptions, triggers, fault triggers, locks, scripts, bulk data or
  updates. A role whose list for a method is narrowed reaches them with that
  method only where a weaker role whose level has the route is allowed it by its
  own list for that method, a list at its default included. A write of a role
  with any narrowed list also needs a ``GET`` grant of the address, from its own
  ``GET`` list or from that of a weaker role whose level reads the address. A
  role whose lists are all at their default (``["/**"]``) keeps them.
* A trailing ``/`` is authorized exactly like the same path without it.
* The gateway the client talks to takes the decision, on its own entity ids,
  before it forwards anything. A request it refuses does not reach a peer, and
  the peer does not have to carry the same lists. For a narrowed role the data
  of a peer's entity is bound to the data list the peer reported to this
  gateway, as for a local entity. Its operations and configurations are
  forwarded once an entry covers the address.
* In ``runtime_only`` discovery an app id is the bare node name and can move to
  another node, and there are no areas. The gateway logs one warning at start
  for each entry that names an app, and for each area entry, the wildcard
  ``/areas/*`` included. The host component covers the
  apps only while ``discovery.runtime.default_component.enabled`` is true.
  Entries for areas and sub-components need a manifest (``manifest_only`` or
  ``hybrid``). Functions exist in ``runtime_only`` too, one per top-level
  namespace, while ``discovery.runtime.create_functions_from_namespaces`` is
  true (the default). A narrowed list with ``hybrid`` discovery
  that fell back to ``runtime_only`` (the manifest is missing or does not load)
  stops the gateway at start.

A complete configuration for three user levels is in :ref:`role-lists-example`.

Anything the gateway cannot honour ends the process at start, with one line
that names the parameter, and the entry when the rule is about one. The list of
messages is in :ref:`role-list-refusals`.

.. _role-view:

Showing a role only what it may read
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Without further configuration a role refused on ``/apps`` cannot find the entity
it was granted. With ``auth.hide_inaccessible: true`` the gateway builds the
role's view: what the role may ``GET``, and the way to it. The flag needs the
same authentication as the lists (``auth.enabled`` true, ``require_auth_for:
"all"``) and the same restrictions on ``auth.public_routes``.

* The four entity lists are always readable. They hold exactly the entities the
  role sees.
* A role sees an entity when an entry of its ``GET`` list (its own or a weaker
  role's) names it in any form (whole entity, a family of it, a resource of
  it), when a whole-entity entry names one of its ancestors, or when it is an
  ancestor of an entity the role sees. An area above a granted app is seen as a
  container: ``GET /areas/<id>`` answers with the area's identity and a
  ``capabilities`` array holding only the collections and relations the role
  can open there. The URI fields of the response stay. A family entry
  (``/**/status``) makes an entity visible only when that family has a ``GET``
  route for the entity's type.
* ``capabilities`` names only collections and relations a ``GET`` is not refused
  on. A relation list is readable when it leads from a visible entity to a visible
  one (``subareas``, ``components``, ``contains`` of an area, ``subcomponents``
  and ``hosts`` of a component) and holds only visible entities. Any other
  relation list of the entity (``depends-on``, ``is-located-on``,
  ``belongs-to``) is refused unless an entry grants it.
* An entity the role does not see is refused on its detail and is absent from
  every list and every member field: the entity lists, every relation list, the
  ``capabilities`` array (both copies, the root one and the one under
  ``x-medkit``) and ``x-medkit.hosts`` of a function. A listed entity is one
  whose own address a ``GET`` does not refuse, and the other way round.
* References stay as they are: ``depends_on`` and ``is_located_on`` of an entity
  and the reporting sources of a fault are not filtered.
* ``admin``, and a role whose ``GET`` list is the default, see every entity and
  resource, and those responses are the ones a gateway without the flag gives.
  The ``/docs`` documents are the exception, below.
* A relation list names an entity the gateway does not hold (a declared
  ``depends_on`` target that does not exist) when a ``GET`` of that entity's
  address is not refused.
* Entities are read for each request, so a node that appears is hidden from a
  role that no entry matches from its first request.
* ``GET <address>/docs`` is readable when ``GET <address>`` is, the way to the
  granted included. An entity or resource document holds exactly the operations
  the role may call on that entity, and the paths that carry at least one of
  them: a path with no ``GET`` route, such as ``PUT /apps/<id>/status/start``,
  stays when the role may call its ``PUT``. An item route such as
  ``GET /apps/<id>/configurations/{config_id}`` stays when the role may call it
  on every resource, or on one resource an entry names on that entity. The main
  ``GET /docs`` holds
  the operations the role can call on at least one address, judged per route from
  the lists; plugin routes are ``admin``-only and absent. This holds for every
  role but ``admin``, its lists at their defaults or not: a role at its default
  lists loses the operations above its level and the plugin routes. ``admin``
  gets the document a gateway without the flag serves. The ``security`` of each
  operation and the ``components`` section are unchanged. The document cache
  keeps each role's documents apart.

Resource lists
^^^^^^^^^^^^^^

The same rule applies to the lists of ``data``, ``operations``,
``configurations`` and ``faults`` of every entity type, aggregated addresses
included: a list holds exactly the resources whose own address a ``GET`` does
not refuse.

* A collection in which an entry grants a resource is readable even when no entry
  covers the whole collection. It holds the granted resources that exist, and it
  is empty before the first one exists. A collection in which no entry grants a
  resource is refused. A role that holds the whole collection gets the full list.
* A parameter the role may not read is absent from the configurations response
  everywhere: as an item, in the copy under ``x-medkit.parameters`` and in any
  count (``x-medkit.count`` and ``total_count`` of data, operation and fault lists).
* The member and node fields of a list name only members and nodes that own a resource
  the role is shown: ``source_ids``, ``aggregation_sources`` and ``queried_nodes``.
  ``peer_dropped_items`` leaves out the items the role may not read; an entry without a
  ``source_id`` names no item and stays. An item keeps its
  own ID (``app:param``) and its provenance.
* ``unavailable_nodes`` and ``failed_nodes`` name a node only when the role holds the
  whole collection or an entry names the node's member with a member half; a ``*`` in
  the member half names every member it matches. An entry without a member half
  (``gain``, ``*``) makes every member asked, but names none.
* A bulk configuration delete (``DELETE <entity>/configurations``) needs a ``GET`` grant
  of the whole collection, because a write needs read, so its answer is not filtered.
* A configuration or operation granted with a member half
  (``/components/rig/configurations/app_one:gain``,
  ``/components/rig/operations/app_one:calibrate``) is listed under that ID on any
  component, area or function, also one with a single app. A data list names its items
  by topic path, and names one ``<member>:<path>`` only when two gateways each contribute
  an item under that path. A data grant with a member half
  (``/components/rig/data/app_one:battery``) opens that address and lists only such a
  qualified copy (``app_one:/battery``). Grant the topic path
  (``/components/rig/data/battery``) to see the topic listed under its path.
* An error of a collection the role holds only in part, forwarded or returned by a plugin, keeps
  its status and ``error_code`` and carries a fixed message and nothing else. Every forwarded
  answer of such a collection that is not a 200 is answered so, also one that is not JSON or not
  a JSON object; it carries an ``error_code`` only when the peer sent one in a JSON object. The
  ``x-medkit`` of a plugin or forwarded list keeps only the counts, ``peer_dropped_items``, the
  member and node lists and ``parameters`` the gateway recomputes. A forwarded 200 answer that is
  not a JSON object is ``403``.
* ``component_count`` of an area's fault list counts the components that own a shown fault,
  app-backed and external. The field is left out when a shown fault comes from a source that
  no component owns here, and when a shown fault came from a peer.
* A configuration list is the only list that asks member nodes; data and operation
  lists are read from the discovery cache. A configuration list does not ask a member
  that no entry names. An entry such as ``/components/rig/configurations/app_one:gain``
  names ``app_one``. An entry without a member half
  (``/components/rig/configurations/gain`` or ``*``) cannot name its owner before
  asking, so every member is asked. A member that another gateway owns is asked through
  that gateway, one request per member, and its items are listed as ``member:name``.
* An entry without a member half covers the item in every member, as the rules above
  say: ``gain`` covers ``app_one:gain`` and ``app_two:gain``, which are listed and can
  be read. An entry with a member half does not cover the bare ID.
* Lists merged from peer gateways and lists returned by plugins are filtered by the
  ID field of the collection (``id``, ``fault_code``, or the string itself). A
  plugin list whose ``items`` is not an array, or has an element without a usable ID,
  is served only to a role that holds the whole collection and is refused to any other.
* What a peer answers for a remote entity - its detail, its relation lists and its
  collection lists - is filtered on this gateway by the same view before it is sent.
  The answer is first rewritten to the IDs this gateway serves, as every forwarded
  answer is, so the view judges and lists an entity this gateway renamed on collision
  under that name (``<peer>__<id>``). The detail of a function keeps in
  ``x-medkit.hosts`` only the hosts the role sees. The ``count`` and ``total_count``
  of ``x-medkit`` follow the shown items, and in a collection list that names
  ``aggregation_sources`` ``app_count`` and ``host_count`` follow the shown sources. Other top-level fields of the body pass as the peer sent them.
  The peer runs no lists of its own. In a forwarded configuration list the nodes
  that did not answer (``unavailable_nodes``, ``failed_nodes``) are left out, because
  this gateway cannot tell which items they own.
* Logs are one collection: granted or refused whole, never filtered per entry.
* On an entity whose faults come from the fault manager, ``GET`` and ``DELETE`` of
  ``<entity>/faults/<code>`` answer a code the entity does not hold with one ``404``,
  whether the code exists on another entity or not. On a plugin entity with its own
  fault provider the plugin answers a code the fault manager does not hold for that
  entity, except ``DELETE`` of a code the fault manager holds for another entity: the
  gateway refuses it with its own ``404``.
* A fault record can be held by several entities. When a lock on one the role does not
  see refuses the clear, the ``409`` names neither that entity nor its lock.

Limits: the flag filters entity lists, relation lists, ``capabilities``, the
member fields of an entity, the resource lists above and the ``/docs`` documents.
The global ``/faults`` and ``/faults/stream``, ``GET /``, ``/health`` and
``/version-info`` are not changed by it. A fault's ``reporting_sources`` and the
``member_ids`` of a list item are provenance of an item the role is shown and
stay. The entities a role sees are read from one snapshot of the entity tree,
taken when the request's decision or its filter first needs it; other reads of
the same request can see a newer state. Every element a list shows was readable
at some instant of the request, and a ``GET`` of it a moment later can still
answer 404 when the entity has gone.

.. _role-lists-example:

Example for three user levels
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Four clients use the robot. The developer (``admin``) and the field tuner
(``configurator``) keep everything their level allows. The technician
(``operator``) reads the battery state, the faults of the navigation area and the
diagnostic operations, starts those operations and clears single faults of the
area. The monitor (``viewer``) reads the global fault list and nothing else.
With ``auth.hide_inaccessible`` each of them is shown only that.

Area entries need a manifest. This one (``robot_manifest.yaml``) declares the
area ``navigation`` and three apps in it:

.. code-block:: yaml

   manifest_version: "1.0"
   metadata:
     name: "robot"
     version: "1.0.0"
   areas:
     - id: navigation
       name: "Navigation"
   components:
     - id: nav-computer
       name: "Navigation computer"
       area: navigation
   apps:
     - id: battery_monitor
       name: "Battery monitor"
       is_located_on: nav-computer
       ros_binding: {node_name: battery_monitor, namespace: /}
     - id: diagnostics
       name: "Diagnostics"
       is_located_on: nav-computer
       ros_binding: {node_name: diagnostics, namespace: /}
     - id: lidar
       name: "Lidar"
       is_located_on: nav-computer
       ros_binding: {node_name: lidar_sensor, namespace: /perception/lidar}

The gateway configuration (``robot_params.yaml``). The operator's ``PUT`` list
is empty because an untouched one would be wider than its ``GET`` list. Replace
the secret and the client secrets as described in :ref:`auth-basic-setup`, and
set the manifest path:

.. code-block:: yaml

   ros2_medkit_gateway:
     ros__parameters:
       discovery:
         mode: "hybrid"                # area entries need a manifest
         manifest_path: "/path/to/robot_manifest.yaml"
       auth:
         enabled: true
         jwt_secret: "CHANGE-ME-use-openssl-rand-base64-32"
         require_auth_for: "all"
         hide_inaccessible: true
         clients:
           - "developer:REPLACE_WITH_STRONG_SECRET:admin"
           - "tuner:REPLACE_WITH_STRONG_SECRET:configurator"
           - "technician:REPLACE_WITH_STRONG_SECRET:operator"
           - "monitor:REPLACE_WITH_STRONG_SECRET:viewer"
         roles:
           viewer:                     # the global fault list, nothing else
             GET: ["/faults"]
           operator:                   # technician: viewer plus this
             GET:
               - "/areas/navigation/faults"
               - "/apps/battery_monitor/data/battery_state"
               - "/apps/diagnostics/operations"
             POST: ["/apps/diagnostics/operations"]
             PUT: [""]
             DELETE:
               - "/apps/diagnostics/operations"
               - "/areas/navigation/faults/*"
           # configurator takes no entries: field tuner, everything its level allows
           # admin takes no entries: developer, everything

.. code-block:: bash

   ros2 launch ros2_medkit_gateway gateway.launch.py config_file:=robot_params.yaml

What each client gets:

* ``monitor``: ``GET /faults`` and ``/faults/stream``. The four entity lists
  answer and are empty, and every entity is refused. ``GET /docs`` describes
  the server routes, the entity lists and the fault list.
* ``technician``: ``/areas`` lists ``navigation`` and ``/apps`` lists
  ``battery_monitor`` and ``diagnostics``. ``GET /apps/battery_monitor/data``
  lists ``battery_state`` only. ``POST
  /apps/diagnostics/operations/<operation>/executions`` starts an operation and
  ``DELETE /areas/navigation/faults/<code>`` clears one fault. Refused:
  ``DELETE /areas/navigation/faults``, ``DELETE /faults``, writing a topic, the
  ``lidar`` app and every configuration.
* ``tuner``: every route of its level, for example
  ``PUT /apps/diagnostics/configurations/<parameter>``. Its ``GET /docs`` leaves
  out the ``admin``-only operations and the plugin routes.
* ``developer``: everything.

Where the table comes from
~~~~~~~~~~~~~~~~~~~~~~~~~~

Each route declares its own weakest caller at the point it is registered, and
that single declaration produces both halves of the contract:

* the permission entries ``AuthManager::check_authorization`` matches against,
  and
* the ``security`` requirement the served OpenAPI document publishes for that
  operation - ``GET /api/v1/docs`` names the role each endpoint needs.

Enforcement fails closed: a path no entry matches is refused, so an endpoint's
published role is the role the gateway actually demands rather than a separate
claim about it.

Two consequences worth knowing:

* **Plugin-served routes are ``admin``-only.** A plugin mounts its routes
  directly on the HTTP server, outside the route registry, so no per-route
  declaration describes them. They are covered only by the admin wildcards, and
  the document publishes ``admin`` for them.
* **The document reflects this deployment, not the product.** With
  ``auth.enabled`` false the gateway serves every endpoint unauthenticated and
  the document publishes no roles at all. With it true, ``require_auth_for``
  still decides how much is checked - under ``write`` a GET is served without a
  token even though its operation names the role the table would grant.

.. _auth-basic-setup:

Basic Setup
-----------

1. **Create a configuration file** (``auth_params.yaml``):

   .. code-block:: yaml

      ros2_medkit_gateway:
        ros__parameters:
          auth:
            enabled: true
            jwt_secret: "CHANGE-ME-use-openssl-rand-base64-32"
            jwt_algorithm: "HS256"
            token_expiry_seconds: 3600
            refresh_token_expiry_seconds: 86400
            require_auth_for: "write"
            issuer: "ros2_medkit_gateway"
            clients:
              - "admin:REPLACE_WITH_STRONG_SECRET:admin"
              - "operator:REPLACE_WITH_STRONG_SECRET:operator"
              - "viewer:REPLACE_WITH_STRONG_SECRET:viewer"

   .. danger::

      **Never use example credentials in production.** Generate strong secrets with
      ``openssl rand -hex 32`` and keep them out of version control. A hex
      secret has no ``+`` or ``%``, so ``curl -u`` and Postman send it as it is.

2. **Launch with authentication:**

   .. code-block:: bash

      ros2 launch ros2_medkit_gateway gateway.launch.py \
        config_file:=auth_params.yaml

Using Authentication
--------------------

**Step 1: Get an access token**

.. code-block:: bash

   curl -X POST http://localhost:8080/api/v1/auth/authorize \
     -H "Content-Type: application/json" \
     -d '{
       "grant_type": "client_credentials",
       "client_id": "admin",
       "client_secret": "YOUR_ADMIN_SECRET"
     }'

Response:

.. code-block:: json

   {
     "access_token": "eyJhbGciOiJIUzI1NiIs...",
     "token_type": "Bearer",
     "expires_in": 3600,
     "refresh_token": "dGhpcyBpcyBhIHJlZnJlc2g...",
     "scope": "admin"
   }

**Step 2: Use the token**

.. code-block:: bash

   TOKEN="eyJhbGciOiJIUzI1NiIs..."

   # Protected endpoint (POST requires auth in "write" mode)
   curl -X POST http://localhost:8080/api/v1/components/calibration/operations/calibrate/executions \
     -H "Authorization: Bearer $TOKEN" \
     -H "Content-Type: application/json" \
     -d '{}'

**Step 3: Refresh the token**

Refreshing needs the client's credentials, and the refresh token must have been
issued to that client. ``curl -u`` sends them as HTTP Basic:

.. code-block:: bash

   curl -X POST http://localhost:8080/api/v1/auth/token \
     -u "admin:YOUR_ADMIN_SECRET" \
     -d grant_type=refresh_token \
     -d refresh_token=dGhpcyBpcyBhIHJlZnJlc2g...

RFC 6749 form-urlencodes the id and the secret before base64. ``curl -u`` and
Postman's Basic auth do not, which makes no difference for ids and secrets of
letters, digits and ``-._~``. Percent-encode any other character for Basic:
``+`` as ``%2B`` and ``%`` as ``%25``, else the gateway reads ``+`` as a space
and refuses the secret. ``client_id`` and ``client_secret`` in the body work too; sending
both forms is refused with ``400 invalid_request``.

Over plain HTTP the client secret travels in clear text. When clients
authenticate over a network, serve the gateway over HTTPS
(``gateway_https.launch.py``, see :doc:`/tutorials/https`) or behind a TLS
proxy.

A refresh token that is unknown, expired, revoked or issued to another client
answers ``400 invalid_grant``; missing or wrong client credentials answer
``401 invalid_client``.

**Step 4: Revoke a token**

.. code-block:: bash

   curl -X POST http://localhost:8080/api/v1/auth/revoke \
     -u "admin:YOUR_ADMIN_SECRET" \
     -d token=dGhpcyBpcyBhIHJlZnJlc2g... \
     -d token_type_hint=refresh_token

Revoke the **refresh** token: that withdraws it and every access token minted
from it. An access token is not revocable on its own: it answers
``400 unsupported_token_type`` and nothing changes. A client revokes only its
own refresh tokens; another client's answers ``400 invalid_grant``. A token
that does not verify here answers ``200`` and changes nothing. A refresh token
past its expiry can still be revoked, so the access tokens minted from it just
before it expired are withdrawn too.

Every answer the three ``/auth/*`` handlers write carries
``Cache-Control: no-store`` and ``Pragma: no-cache``. Two answers come before
the handler and carry neither: the rate limiter's ``429``, and the ``413``
the HTTP server can answer for an over-large body.

.. note::

   Changes for existing clients: refresh and revoke need the client's
   credentials; ``/auth/authorize`` without credentials answers ``401``; an
   invalid refresh token answers ``400``, not ``401``; revoking an access token
   answers ``400``; a missing ``grant_type`` answers ``invalid_request``.

A revocation also ends a stream or download this gateway serves, opened with
an access token minted from that refresh token, at its next keepalive, event or
chunk. A request forwarded to a peer completes like any other request.

Each login stores one refresh record. ``auth.max_refresh_tokens_per_client``
(default 100) caps the records per client, revoked ones included: a login at
the cap drops the client's oldest unrevoked refresh token, which then stops
refreshing. The cap never drops a revoked record; the sweep drops it once the
access tokens minted from it have expired, by the later of the last reserved
``exp`` and ``min(expires_at, revoked_at)`` plus ``auth.token_expiry_seconds``.
When
revoked records fill the cap, a login answers 429 with ``Retry-After`` until
the oldest is swept. That blocks only that client.

Revoking a token with no login record here - minted by another gateway, or
dropped by the cap - records it in a pool of its own per client, capped at the
same value and kept to the token's ``exp`` plus ``auth.token_expiry_seconds``.
That pool never blocks a login; when it is full, ``POST /auth/revoke`` answers
503 with ``Retry-After``.

What a Token Is Worth
---------------------

**The role comes from the gateway that answers.** Each gateway reads ``sub``
against its own ``auth.clients`` and grants the role listed there. The ``role``
claim in the token is not read: any value, or none, is accepted. A client that
is ``admin`` on one gateway
and ``viewer`` on another may only read on the second, whichever of them minted
the token.

**Access tokens survive a restart.** They are judged on the signature, the
issuer, the expiry, and the client named in ``sub`` existing and being enabled
here. None of that depends on the process that issued the token.

**A token is in JWS compact form or it is invalid.** Three base64url parts
joined by ``.``, with no padding (RFC 7515 section 7.1). The gateway refuses a
token when:

- it has other than three parts, or a character outside ``A-Z``, ``a-z``,
  ``0-9``, ``-`` and ``_``;
- a part is empty, or has a length that leaves 1 when divided by 4;
- the last character of a part sets a bit past the part's final byte. RFC 4648
  section 3.5 leaves those bits zero; another spelling of the same bytes is
  refused, not decoded.

Such a token is refused before it is decoded, with the answer each entry point
gives a token that is not valid:

- in the ``Authorization`` header, ``401 invalid_token``;
- as the ``refresh_token`` of ``POST /auth/token``, ``invalid_grant``;
- as the ``token`` of ``POST /auth/revoke``, ``200`` with
  ``{"status": "revoked"}``, the answer to every token (RFC 7009 section 2.2).
  Nothing is revoked.

**Refresh tokens do not.** Exchanging one needs the record the issuing gateway
wrote when it minted the pair, and the records live in process memory. After a
restart, ``POST /auth/token`` answers ``invalid_grant`` and the client
authenticates again with its client id and secret.

**Revocation is per gateway.** The refresh records are a denylist: a revoked
record refuses the access tokens minted from it, and a token with no record is
judged on the checks above. Under ``aggregation.forward_auth`` a peer accepts a
token the aggregator minted. ``POST /auth/revoke`` on the peer, with the
refresh token it was minted from and the credentials of the client it was
issued to, refuses it there: the peer writes a revoked record for a token it
never issued, if it lists the client. Another client of the peer cannot revoke
it. The aggregator
keeps accepting it. A revocation is also lost at a restart, and the withdrawn
access tokens are honoured again for at most ``auth.token_expiry_seconds``.
Where a revocation must hold everywhere and across restarts, disable the client
in ``auth.clients`` on every gateway.

Gateways that share a signing configuration share ``auth.token_expiry_seconds``
too. A peer keeps its record of a foreign revocation until the token's own
``exp`` plus the peer's access lifetime. The issuer mints no access token after
that ``exp``, and the peer reads both ``exp`` values against its own clock, so
a clock difference between the gateways does not shorten the revocation. A
shorter access lifetime on the peer does: the record goes while access tokens
the issuer minted near ``exp`` are still live.

Production Recommendations
--------------------------

1. **Use a strong, random secret:**

   .. code-block:: bash

      # Generate a secure secret
      openssl rand -hex 32

2. **Store secrets securely:**

   - Use environment variables or secret management systems
   - Never commit secrets to version control

3. **Use short token expiry:**

   - Access tokens: 15-60 minutes
   - Refresh tokens: 8-24 hours

4. **Consider RS256 for distributed systems:**

   RS256 uses asymmetric keys, allowing verification without sharing the signing key.

   .. code-block:: yaml

      auth:
        enabled: true
        jwt_algorithm: "RS256"
        jwt_secret: "/path/to/private_key.pem"
        jwt_public_key: "/path/to/public_key.pem"

5. **Always use HTTPS in production:**

   See :doc:`https` for TLS configuration. ``config/gateway_params.secure.yaml``
   is a ready profile: authentication for every route and TLS 1.3, with the
   secrets from ``MEDKIT_JWT_SECRET`` and ``MEDKIT_CLIENTS``.

Troubleshooting
---------------

**"Invalid token" error**

- Check that the token hasn't expired
- Verify the ``Authorization`` header format: ``Bearer <token>``
- Ensure the JWT secret matches between token generation and verification

**"Insufficient permissions" error**

- Check that your client has the required role
- Verify the operation matches the role's permissions

**Token refresh fails**

- A refresh answers the same refresh token, which stays usable until it expires
- Check that the refresh token hasn't been revoked
- After a gateway restart, authenticate again: refresh records do not survive it

See Also
--------

- :doc:`https` - Enable TLS/HTTPS
- `JWT.io <https://jwt.io/>`_ - Debug and verify JWT tokens
