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

``AuthManager::check_authorization``
  Runs the built-in lookup first. If it allows the request and a policy that is
  not the default is installed, it classifies the request and asks the policy.
  Only ``GET``, ``POST``, ``PUT`` and ``DELETE`` reach the policy.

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
   level can match it.
#. A write list that reaches a route the role's ``GET`` lists do not grant. The
   default ``/**`` is not exempt.
#. A narrowed list with no effect: the role already inherits every route of that
   method at its level.
#. An entry form or family that is not supported yet. The families a list may
   name are one constant; a family the gateway registers later stays closed to
   lists until it is added there.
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

* The built-in table matches the path literally, so a trailing ``/`` is refused
  for every role below ``admin`` before the lists are asked. The lists classify
  the spelling as the same address; the table decides first.
* Routes mounted outside the registry (plugin routes, Swagger UI pages) have no
  address and are admin-only in the built-in table.
* Request-time entity-tree walks, resource ids and response filtering are not
  part of this mechanism yet.
