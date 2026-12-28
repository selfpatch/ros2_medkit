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

``ThreadSafeEntityCache::get_parent_entities``
  The parents of one entity that exist in the cache: an app's component, a
  component's area and parent component, an area's parent area. The policy
  reads it on each decision; nothing about the tree is copied into the policy.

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
  no resource id, so no resource entry covers it.
* a whole-entity entry (``/areas/a``): the entity, its landed families, the
  entity list of its type when the id pattern is ``*``, and every entity below
  it. Non-landed families are never covered by an entity entry.

The entity tree is walked up from the requested entity: an app's component, a
component's area and parent component, an area's parent area. The visited set is
keyed by (type, id), so a cycle or a self-parent ends the walk. Only parents that
exist in the cache take part. The walk reads one cache generation: the
generation is read before and after and the walk is repeated when it moved; if
it keeps moving, only the requested entity is matched. A function has no parents
and does not cover its apps. Startup sees no tree, so a literal entity may sit
below an area or a component for the write-needs-read comparison, and the
request-time condition above decides.

Data bound to the entity
------------------------

For a role with a narrowed list, ``GET`` and ``PUT`` on ``/<entity>/data/<id>``
check the item against the entity's own data list (``get_entity_data``) before
the entity is validated, because validation is what forwards a request to a
peer. An item outside the list answers 404 ``x-medkit-ros2-topic-unavailable``.
The handler learns the role by validating the bearer token again
(``HandlerContext::caller``); a failure there is a 401 ``rbac_refusal``. An
entity that is not in the cache (a plugin entity, an unknown id) is left to
validation and the provider.

Startup rules
-------------

The rules run in this order and the first that fires decides. Each ends the
process with exit code 1 and one ``FATAL`` line carrying the rule's phrase (see
:ref:`role-list-refusals`).

#. Lists need authentication in force for every request. The state in force is
   judged: the environment can turn authentication on and force ``all``, or off.
#. Unknown keys under ``auth.roles`` - checked where the parameters are read, since
   the keys are not declared.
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
#. An entry form or family that is not supported yet. The families a list may
   name are one constant; a family the gateway registers later stays closed to
   lists until it is added there.
#. A list is narrowed and ``hybrid`` discovery fell back to ``runtime_only``.
#. ``auth.hide_inaccessible: true``.
#. ``auth.public_routes`` naming anything but ``/``, ``/health`` and
   ``/version-info`` while a list is narrowed. A public route is answered with no
   role, so it would be a hole through the lists.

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
* Response filtering is not part of this mechanism yet.
