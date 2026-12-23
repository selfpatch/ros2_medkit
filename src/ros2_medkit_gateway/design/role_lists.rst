Role lists
==========

``auth.roles.<role>.<METHOD>`` narrows what a built-in role may call. The
built-in table stays the ceiling and is asked first; the lists are asked
second and can only refuse. This page describes the mechanism. Operator-facing
rules are in :ref:`role-lists`.

Components
----------

``auth::RolePolicy`` (``core/auth/role_policy.hpp``, ROS-free)
  Compiles the lists once at construction and answers
  ``allows(role, method, address, tree)``. No pattern is compiled per request.

``RouteRegistry::route_shapes()``
  Hands the policy every registered route, hidden ones included, in
  registration order: method, OpenAPI template, the cpp-httplib pattern and the
  role the route declared.

``ThreadSafeEntityCache::get_lineage`` and ``get_topology``
  ``get_lineage`` returns an entity and every entity above it: an app's
  component, a component's area and parent component, an area's parent area.
  ``get_topology`` returns every entity with those parents. Both read one cache
  state under one lock. The policy reads them on each decision; nothing about
  the tree is copied into the policy.

``auth::RoleView`` (``core/auth/role_view.hpp``) and ``HandlerContext::view``
  What one role sees in one request, built from a fresh cache read. See
  `The view`_.

``AuthManager::check_authorization``
  Drops one trailing ``/`` from the path, then runs the built-in lookup. If it
  allows the request and a policy that is not the default is installed, it
  classifies the request and asks the policy. Only ``GET``, ``POST``, ``PUT``
  and ``DELETE`` reach the policy.

``RESTServer::setup_routes()``
  Builds the policy at the end, after the routes and the built-in table exist.
  A ``PolicyConfigError`` is logged as one ``FATAL`` line and rethrown, so
  ``main()`` exits with code 1.

Classifying a request
---------------------

The policy has to judge the route that will run. ``classify`` therefore walks
the route shapes in registration order and takes the first pattern of the
request's method that matches, the way cpp-httplib dispatches. A hand-written
parser would disagree with the router on multi-segment ids (``data_id``,
``config_id`` and ``operation_id`` take ``(.+)``) and on ``<path>/docs``.

The address is read from the matched template:

* ``/``, ``/health``, ``/version-info``, the main ``/docs`` and ``/auth/*`` are
  server routes. Lists never apply to them.
* ``/{type}`` is an entity list; ``/{type}/{id}`` an entity;
  ``/{type}/{id}/{family}[/{resource}]`` a family of an entity.
* Any other route is global; its first segment is the family (``/faults``,
  ``/faults/stream``).
* ``<path>/docs`` takes the address of ``<path>`` and is marked as docs.
* A route with two entity parameters (``/areas/{a}/subareas/{s}/bulk-data``) and
  a request no route matches have no address of their own; only ``/**`` covers
  them.

Decision
--------

For ``viewer``, ``operator`` and ``configurator`` on an address that is not a
server route::

   allowed := own list covers the address (the default list covers all)
              or a weaker role, whose level admits the route, is allowed
   and, for POST/PUT/DELETE on a narrowed role,
              the role's effective GET grants cover the address

``admin`` and server routes use the built-in table alone. The last line makes
a write need read at request time; the startup rule below makes the same
promise on the entries.

What an entry covers:

* ``/**``: every address.
* a global entry (``/faults``): that global and its sub-routes.
* a family entry (``/apps/x/data``, ``/**/data``): that family of the matching
  entities, all its resources, not the entity and not the entities below it.
* a resource entry (``/apps/x/data/battery``, ``/faults/stream``): that
  resource and its sub-routes, not the collection list. The resource id is
  matched whole and ``*`` in it matches any run of characters, ``/`` included;
  it is the only special character. A request's resource id is read from the
  matched template, not from the URL text, and compared without a leading or
  trailing ``/`` (the path is already percent-decoded). A collection address has
  no resource id, so no resource entry covers it. On a component, area or function
  the ID of a ``data``, ``operations`` or ``configurations`` resource is split into
  ``member:item`` where the family's handler splits it (``RolePolicy::member_split``):
  configurations at the first ``:`` after a member other than the entity itself, as
  ``address_parameter`` does; data and operations at the first ``:`` when the
  entity's collection is aggregated (an area or a function always, a component when
  it hosts an app), as ``parse_member_qualified_id`` does. An entry without a member
  half is compared with the item half of a split ID and covers it when the member
  half is a member of the entity (``get_members``); an entry with a member half, and
  any entry on an ID that is not split, is compared with the whole ID
  (``RolePolicy::covers_entity_resource``). Startup sees no tree and takes a prefix
  to be a member and a component to host apps. An entry with a member half does
  not cover the bare ID.
* a whole-entity entry (``/areas/a``): the entity, its landed families (the
  families a list can name, see :ref:`role-lists`), the entity list of its type
  when the id pattern is ``*``, and every entity below it. Other families are
  never covered by an entity entry.

The entity tree is walked up from the requested entity by one
``ThreadSafeEntityCache::get_lineage`` call, under one lock, so the walk sees one
cache state: an app's component, a component's area and parent component, an
area's parent area. The visited set is keyed by (type, id), so a cycle or a
self-parent ends the walk. Only parents that exist in the cache take part. A
decision walks at most once and keeps the result. A function has no parents
and does not cover its apps. Startup sees no tree, so a literal entity may sit
below an area or a component for the write-needs-read comparison, and the
request-time condition above decides.

Data bound to the entity
------------------------

For a role with a narrowed list, ``GET`` and ``PUT`` on ``/<entity>/data/<id>``
check the item against the data list of the entity of the route's type
(``get_app_data``, ``get_component_data``, ``get_area_data`` or
``get_function_data``) before the entity is validated, because validation is what
forwards a request to a peer. An item outside the list answers 404
``x-medkit-ros2-topic-unavailable``. The handler learns the role by validating the
bearer token again (``HandlerContext::caller``); a failure there is a 401
``rbac_refusal``. An entity this gateway does not know, and a plugin entity, are
left to validation and the provider.

Startup rules
-------------

The rules run in this order and the first that fires decides. Each ends the
process with exit code 1 and one ``FATAL`` line carrying the rule's phrase (see
:ref:`role-list-refusals`).

#. Unknown keys under ``auth.roles``. Only the twelve list keys are declared, so
   the ``GatewayNode`` constructor reads the parameter overrides and refuses any
   other key under ``auth.roles`` there, before the policy is built.
#. Lists, or ``auth.hide_inaccessible``, need authentication in force for every
   request. The state in force is judged: the environment can turn authentication on and force ``all``, or off.
#. Entry syntax.
#. An entry above the ceiling: no route of that method at or below the role's
   level can match it. A resource entry needs a route of that method at the
   role's level whose resource position it can match: a literal such as
   ``status/restart`` is compared with the entry's pattern.
#. A write list that reaches a route the role's ``GET`` lists do not grant. The
   default ``/**`` is not exempt. A resource entry reaches the resource pattern
   it names, and a family entry reaches every resource of the family.
#. A narrowed list with no effect: the role already inherits every route of that
   method at its level.
#. An entry that names a family outside the landed families
   (``kLandedEntityFamilies`` and ``kLandedGlobalFamilies``). A family the gateway
   registers later stays closed to lists until it is added there.
#. A list is narrowed and ``hybrid`` discovery fell back to ``runtime_only``.
#. ``auth.public_routes`` naming anything but ``/``, ``/health`` and
   ``/version-info`` while a list is narrowed or ``auth.hide_inaccessible`` is true. A public route is answered with no
   role, so it would be a hole through the lists. The entry is classified like a
   request, so the router's one optional trailing ``/`` (``RouteRegistry::to_regex_path``)
   is accepted. A ``/docs`` address of one of the three is refused too: the docs route
   answers it, not the server route.

The view
--------

With ``auth.hide_inaccessible`` on, ``RolePolicy::allows`` has one more way to
say yes for a ``GET``: the address is on the way to something the role is
granted. The entity lists are always on the way. An entity is on the way when
the role sees it, and a relation list of it is on the way when it holds an entity
the role sees and leads from the entity to a descendant (an area's ``subareas``,
``components`` and ``contains``, a component's ``subcomponents`` and ``hosts``).
A collection of ``data``, ``operations``, ``configurations`` or ``faults`` is on the
way when a ``GET`` entry of the role names one of its resources
(``RolePolicy::grants_resource_in``) and the entity type has a ``GET`` route of that
family, whether or not the resource exists yet. ``sees_family`` therefore advertises it.

``RolePolicy::snapshot`` computes the set of entities the role sees from one
``get_topology`` read. An entity is seen directly when a ``GET`` entry of the role
or of a weaker role names it: a family entry only for a type that has a ``GET``
route of that family (read from the route shapes), a whole-entity entry for the
entity and, propagated down the tree once, everything below it. Every ancestor of
a directly seen entity is then marked once. The cost is one pass over the entries
per entity plus one pass over the tree edges; no entry is compiled per request.
The policy keeps the last snapshot of each role and serves it until the generation of the
entity cache moves.

The decision of a request and the filter of its handler share one snapshot:
``AuthManager`` keeps the snapshot the decision read under the request's identity
until the response is written (post-routing handler), and ``HandlerContext::view``
takes it from there. With every list at its default and the flag off no decision stores
a snapshot, and the post-routing handler returns without taking the lock.

``RoleView`` holds that set and answers ``sees_entity`` (an entity the cache does
not hold is decided by ``may_read`` on its own address), ``sees_family`` and
``sees_resource``, through ``RolePolicy::may_read``, which is the level of the
role plus ``allows`` for the same address the middleware judges.
A list therefore shows an element exactly when a ``GET`` of that element is not
refused. ``HandlerContext::view`` returns a view that hides nothing when the flag
is off, when the caller is ``admin`` or when the role's ``GET`` list is the
default; only then is the cache not read. The snapshot of entities is built
when a decision or a filter first needs it.

Resource lists
~~~~~~~~~~~~~~

``RoleView::collection`` returns a ``RolePolicy::Collection`` for one collection
of one entity. It classifies the collection's resource route once and picks the entries
that name a resource of that collection once (``pick_resources``). ``reads(resource_id)``
looks an element up among the exact resources and matches it against the entries with a
``*`` only, so an exact entry adds no cost per element. ``holds_all`` says that no element is hidden, and ``names_member`` says
whether a grant can name a resource owned by a member of an aggregated address
(an entry with a ``member:`` half names that member, an entry without one names every
member, whole-entity and family entries name every member). An entry without a member
half also covers ``member:item`` in every member (see `Decision`_), so what the asked
members return under that entry is listed and can be read.

A configuration or operation item the role may not read under its bare ID is listed under
its member-qualified ID when the role may read that one, on a component, area or function
whatever its member count. A data list names its items by topic path and qualifies a path
with its member only when two gateways each contribute an item under it
(``http::qualify_ambiguous_ids``), so a data grant with a member half opens that address and
lists only such a qualified copy; an entry that covers the topic path lists the item under
its path.

``handlers::ListFilter`` is the one helper the handlers ask. It filters typed items,
JSON items and whole list bodies by their ID field (``id`` or ``fault_code``) and
keeps counts and list-level member fields in step. A configuration list is the only
list built from per-node calls, and it is filtered before a node is queried: members
that are not named are dropped from the query set. Data and operation lists are read
from the discovery cache. Lists from plugins and peers are filtered after the merge,
and a plugin list whose ``items`` is not an array, or has an element that has no usable
ID, is refused to a role that does not hold the whole collection.

``HandlerContext::validate_entity_for_route`` forwards a request for a remote entity
and streams the peer's answer back. With the flag filtering for the caller, the answer
is cut by the same view before it is sent: ``capabilities`` (both copies),
``x-medkit.hosts`` of a function, relation lists and collection lists.

Peer members of a locally served entity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

An area or function declared on both gateways is served here, and some of its members are
peer-owned. With the flag filtering for the caller, the configuration list asks a peer only for
the peer-owned members a grant names, one request per member, addressed by the ID the peer knows
the member by (``peer_entity_id``), the same lookup the forwarding path uses. Each item the peer
returns is qualified with this gateway's member ID (``<member>:<param>``) and then filtered by the
same ``ListFilter``. Without filtering the configuration list asks the peers with the
collection request through ``fan_out_collection``.

Forwarded answers
~~~~~~~~~~~~~~~~~

The answer of a peer is cut by the view of the caller before it is sent.

* The answer is filtered after ``serve_forwarded_answer`` has rewritten it to the IDs this
  gateway serves, so the view judges an entity renamed on collision by this gateway's ID.
* The detail of a function keeps in ``x-medkit.hosts`` only the hosts the role sees.
* Fault items are read for their sources at the top level (``reporting_sources``) and in
  ``x-medkit``.
* For a caller that does not hold the whole collection, an error keeps its status and
  ``error_code`` and carries a fixed message and nothing else. A forwarded answer that is not a
  200 gets this JSON body whatever it held, also when that was not JSON or not a JSON object,
  and an ``error_code`` only when the peer sent one in a JSON object
  (``filter_forwarded_response``). The ``x-medkit`` of a plugin or
  forwarded list keeps only the counts, ``peer_dropped_items`` and the member and node lists and
  ``parameters`` this gateway recomputes. A plugin or forwarded list whose ``items`` is not an
  array, or has an element without a usable ID, is refused with 403. Admin and flag-off
  requests see the body unchanged.

``component_count`` of an area's fault list is the number of components that own a shown fault,
app-backed (mapped by the app's node name, or its ID when it is external) and external
components. The field is left out when a shown source cannot be mapped to a component here,
and when a shown fault came from a peer: a peer's source name may equal a local app's.

``FaultHandlers::get_fault`` and ``clear_fault`` answer a code with no record in the entity's
scope with ``fault_not_in_scope``: one 404, the same whether another entity holds the code or
not. On a plugin entity with its own fault provider the plugin answers such a code, except
that ``clear_fault`` refuses a code the fault manager holds for another entity, as the gateway
does not know what the plugin answers for an unknown code.

``FaultHandlers::record_lock_refusal`` names the locked entity and its lock only when the view
shows that entity. Otherwise the 409 keeps its ``error_code`` and names neither.

Documents
~~~~~~~~~

``<path>/docs`` follows the address of ``<path>``, the way to the granted included,
so a role that sees an entity as a container may read its document.
``CapabilityGenerator::generate_serialized`` takes the caller's ``RoleView`` and
builds the unfiltered document; ``keep_usable`` then cuts it when
``RolePolicy::filters_docs`` holds (the flag is on and the caller is not ``admin``,
its lists at their defaults or not). The ``security`` of an operation and the
``components`` section are left as generated.

* An entity or resource document holds exactly the operations the role may call on
  that entity, and the paths that carry at least one of them. ``RoleView::calls``
  classifies each operation's method and path and asks ``may_call`` against the
  request's entity snapshot. A path is not judged by a read of its own: a path with
  no ``GET`` route (``PUT /apps/<id>/status/start``) stays when the role may call
  its ``PUT``, and a route that names two entities stays on the same rule. A template
  path (``/apps/x/data/{data_id}``) stands for any resource of its family
  (``RolePolicy::may_call_some_resource``): its operation stays when the role may call
  it on the template, which takes an entry that covers every resource, or on a resource
  that an entry of the role or of a weaker role names on that entity. For a write the
  ``GET`` entries are read too, since a write needs read.
* The main document keeps an operation when ``RolePolicy::may_ever_call`` holds for
  its route: the route's level admits the role, and an entry of the role or of a
  weaker role whose level admits the route can reach some address of it (a whole
  area or component also reaches the entities below), or the flag opens it on the
  way (the entity lists; an entity detail of a type the entries can show directly
  or as an ancestor; a resource collection in which an entry names a resource; the
  relation lists that lead to a type the role can see). The decision is per route
  template from the compiled lists, as the startup rules are; the entity tree is not
  read. An operation with no route shape (a plugin route) is admin-only.

Documents stay in one cache whose bound does not change. With the flag on the key
carries the caller's role (``<generation>:<role>:<path>``), so two roles never share
an entry; with it off the key is ``<generation>:<path>``. A filtered
document is stored only when the tree state its view read is the generation the key
names, and the generation has not moved while it was built; otherwise it is served
and not stored.

SOVD mapping
------------

* The routes a list names are the existing SOVD routes of an entity's data,
  operations, configurations, faults, logs and status. No route and no field is
  added.
* The refusal is the OAuth2 ``insufficient_scope`` body the middleware already
  writes for the built-in table.
* Which role may do what stays a gateway decision. Schedules, reasons and
  calendars of access belong in the UI or a small service that calls this API.

Limits
------

* Routes mounted outside the registry (plugin routes, Swagger UI pages) have no
  address and are admin-only in the built-in table.
* An entity entry in ``runtime_only`` discovery: an app id is the node name,
  there are no areas. The policy returns one warning per such entry
  (``RolePolicy::warnings``) and the server logs it.
* A resource name that holds ``*`` cannot be granted on its own: ``*`` is
  always a wildcard in an entry.
* The flag filters entity lists, relation lists, the ``capabilities`` array,
  ``x-medkit.hosts`` of a function, resource lists and their member fields, and
  the ``/docs`` documents. References are not filtered: ``depends_on`` and
  ``is_located_on``, a fault's ``reporting_sources`` and the ``member_ids`` of a list
  item. Nor is the global ``/faults``.
* The entities a role sees are read from one snapshot of the entity tree, taken
  when the request's decision or its filter first needs it; other reads of the
  same request can see a newer state. Every listed element was readable at some
  instant of the request; a ``GET`` of it a moment later can still answer 404.
