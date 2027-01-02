Multi-Instance Aggregation
==========================

This document describes the design of multi-instance peer aggregation in
ros2_medkit_gateway. It covers the entity model changes (SOVD alignment),
entity merge logic, request routing, and mDNS-based auto-discovery.

.. contents:: Table of Contents
   :local:
   :depth: 3

Overview
--------

A single ros2_medkit_gateway instance discovers and serves the ROS 2 entities on
its local machine. In production systems, robots often run multiple processes
across several hosts, containers, or network segments. Multi-instance aggregation
allows a **primary gateway** to transparently merge entities from one or more
**peer gateways** into a single unified API. Clients see one entity tree and do
not need to know which gateway owns which entity.

.. plantuml::
   :caption: Multi-Instance Aggregation - High-Level Architecture

   @startuml aggregation_overview

   skinparam linetype ortho
   skinparam classAttributeIconSize 0

   class Client << external >>

   package "Primary Gateway" {
       class AggregationManager {
           + fetch_and_merge_peer_entities()
           + fan_out_get()
           + forward_request()
           + check_all_health()
       }
       class EntityMerger {
           + merge_areas()
           + merge_functions()
           + merge_components()
           + merge_apps()
           + get_routing_table()
       }
       class MdnsDiscovery {
           + start()
           + stop()
       }
       class EntityCache
   }

   package "Peer Gateway B" {
       class "REST_API_B" as restB
   }

   package "Peer Gateway C" {
       class "REST_API_C" as restC
   }

   Client --> AggregationManager : HTTP request
   AggregationManager --> EntityMerger : merge remote entities
   AggregationManager --> restB : PeerClient
   AggregationManager --> restC : PeerClient
   AggregationManager --> EntityCache : update with merged entities
   MdnsDiscovery ..> AggregationManager : add_discovered_peer()
   EntityMerger ..> EntityCache : merged entity set

   @enduml

Entity Model (SOVD Alignment)
-----------------------------

Prior to this feature, the gateway used only **Areas**, **Components**, and
**Apps** as entity types. The SOVD spec (ISO 17978) defines a richer hierarchy
where **Components** represent physical hardware (ECUs, hosts) and **Functions**
represent logical capabilities. This feature aligns the entity model:

- **Area** - Physical or logical domain. Manifest-defined only (never
  auto-generated from namespaces).
- **Component** - Physical host or ECU. In runtime-only mode, the gateway
  creates a single Component from the local hostname using ``HostInfoProvider``.
  All Apps discovered on that host are children of this Component.
- **App** - Individual ROS 2 node (unchanged).
- **Function** - Logical capability grouping. In runtime-only mode, each
  ROS 2 namespace becomes a Function entity, grouping the Apps that share
  that namespace. In manifest mode, Functions are explicitly declared.

This mapping aligns with the SOVD view where a Component is "what hosts the
software" and a Function is "what the software does".

.. plantuml::
   :caption: SOVD Entity Model Alignment

   @startuml entity_model

   skinparam linetype ortho
   skinparam classAttributeIconSize 0

   title SOVD Entity Hierarchy

   class Area {
       id: string
       namespace_path: string
       description: string
   }

   class Component {
       id: string
       name: string
       description: string
       area: string
       source: string
   }

   class App {
       id: string
       name: string
       namespace_path: string
       component: string
       source: string
   }

   class Function {
       id: string
       name: string
       hosts: list
       source: string
   }

   Area "1" *--> "*" Component : contains
   Component "1" *--> "*" App : hosts
   Function "1" o--> "*" App : groups

   note right of Component
       In runtime mode: single host
       Component from HostInfoProvider
       with hostname, OS, arch.
   end note

   note right of Function
       In runtime mode: each namespace
       becomes a Function entity.
       In manifest mode: explicitly declared.
   end note

   @enduml

HostInfoProvider
~~~~~~~~~~~~~~~~

``HostInfoProvider`` reads local system information (hostname, OS from
``/etc/os-release``, CPU architecture from ``uname``) and creates a single
``Component`` entity representing the physical host. The Component ID is the
sanitized hostname (lowercase, dots replaced with underscores, truncated to
256 characters).

This replaces the old "synthetic component per namespace" behavior in
runtime-only discovery mode. The single host Component gives the entity tree a
physically meaningful root, and namespace-based grouping is handled by Function
entities instead.

Resource Collections on Functions and Areas
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Functions and Areas expose the aggregating subset of the collections Components
and Apps expose:

- **data** - Aggregated topic data from all hosted entities
- **operations** - Aggregated services and actions from hosted entities
- **configurations** - Aggregated parameters from hosted entities
- **faults** - Aggregated faults from hosted entities
- **logs** - Aggregated log entries from hosted entities

They do not expose ``locks`` or ``scripts`` (components and apps only), nor
``fault-triggers`` (apps only); Areas additionally have no
``cyclic-subscriptions``. What each entity type serves - and therefore what it
advertises in its ``capabilities`` array - is the matrix in
:ref:`sovd-compliance`.

A request to ``/functions/{id}/data`` collects data from the hosts this gateway
serves and fans out to every peer that contributes to the Function (see
:ref:`per-entity fan-out <aggregation-fan-out>`). Each peer answers with its own
view, so a peer can return data of an App this gateway does not list as a host.
Similarly, Area resource collection requests aggregate from all Components
contained in that Area.

Entity Merge Logic
------------------

When entities arrive from a peer gateway, the ``EntityMerger`` applies
type-specific merge rules:

.. plantuml::
   :caption: Entity Merge Logic by Type

   @startuml entity_merge

   title Entity Merge Rules

   start
   :Receive remote entity from peer;
   if (An entity of another type, local\nor this peer's, holds the ID?) then (yes)
       :Prefix remote ID with\npeername__ separator;
       :Add routing entry\n(prefixed ID);
   elseif (Entity type?) then (Area or Function)
       if (Same ID exists locally?) then (yes)
           :Merge into existing entity\n(combine relations/tags);
       else (no)
           :Add as new entity;
           :Add routing entry;
       endif
   elseif (Component) then
       if (Same ID exists locally?) then (yes)
           :Merge metadata (tags, description,\nArea when the local has none);
           :Add provisional routing entry;
       else (no)
           :Add as new entity;
           :Add routing entry;
       endif
   else (App)
       if (Same ID exists locally?) then (yes)
           :Prefix remote ID with\npeername__ separator;
       else (no)
           :Keep original ID;
       endif
       :Add routing entry;
   endif
   :Tag with peer source metadata;
   :Append "peer:<name>" to contributors;
   stop

   @enduml

After every peer has been merged, ``AggregationManager`` runs a
classification pass over the full Component set:

.. plantuml::
   :caption: Component Classification (post-merge)

   @startuml component_classification

   title Component Classification (post-merge)

   start
   :Collect all merged Components
   and per-peer Component claims;
   repeat
     :Pick next Component;
     if (Referenced as parent_component_id
     by any other Component?) then (yes)
       :Classify as hierarchical parent;
       :Remove routing entry\n(serve locally like an Area);
     else (no)
       :Classify as leaf (ECU);
       :Keep routing entry\n(forward to owning peer);
       if (Claimed by >1 peer?) then (yes)
         :Emit LeafCollisionWarning\n(last-writer-wins for routing);
       endif
     endif
   repeat while (more Components?)
   :Attach warnings to /health.warnings;
   stop

   @enduml

**Merge rules summary:**

- **Areas**: Merge by ID. If both local and remote have the same Area ID (e.g.,
  ``root``), they are combined into one entity. Remote-only Areas are added with
  ``source: "peer:<name>"``. No routing table entry is created for merged Areas
  because the local gateway owns the merged entity.

- **Functions**: Merge by ID, combining the ``hosts`` lists from both sides.
  If both gateways expose a ``navigation`` Function, the merged entity lists
  hosts from both gateways, and a local declaration that names no
  dependencies takes the peer's. Same ownership semantics as Areas. A peer host that
  names a peer App the App merge prefixed takes the prefixed id, so it cannot
  bind to the local App with the same id. The merge keeps the other hosts
  the peer declared, as App or as Component, and removes a host the peer
  declared as neither: by the peer's ID it would name the local entity that
  holds that ID here. After the merge and the internal-node filter, the
  gateway keeps only the hosts that name an App or Component it serves.

- **Components**: Merge by ID, combining tags and metadata. Components
  represent either a single physical ECU *or* a hierarchical parent that
  groups other Components across ECUs (``parent_component_id`` is used to
  model the hierarchy). The ownership rule is applied symmetrically to how
  Areas handle shared roots:

  * **Leaf Component** - no other Component in the merged set references it
    as ``parent_component_id``. Leaves are tied to exactly one ECU, so on
    collision the peer owns the runtime state (data, logs, hosts,
    operations, faults). Leaves get a routing table entry and every request
    to their resource collections is forwarded to the peer. The detail
    endpoint is forwarded too, except for a leaf this gateway declares itself
    (``contributors`` includes ``"local"``): its detail is served from the
    merged view, as its other discovery routes (``/subcomponents``,
    ``/hosts``, ``/depends-on``) and the Area listings are, so the Area the
    detail names is the Area that lists the Component. The local declaration
    keeps its Area; one that names none takes the peer's.
  * **Hierarchical parent Component** - referenced as
    ``parent_component_id`` by at least one other Component in the merged
    set (local, remote, or transitively merged from any peer). The parent
    itself has no runtime state; it only groups its children. The parent is
    served locally with the merged view (tags/description/``contributors``
    combined) exactly like an Area. No routing table entry is created for
    a hierarchical parent, even when multiple peers announce it.

  Classification happens after all peers have been merged
  (``classify_component_routing`` in ``aggregation/classification.hpp``) so
  that sub-components arriving from different peers still unlock parent
  behaviour on the primary.

  **Multi-peer leaf collisions** (two or more peers announce the same leaf
  Component ID) are surfaced as structured ``/health.warnings`` entries and
  RCLCPP_WARN log lines; the log line is written when the collision first
  appears and again only after it has gone away and come back, since every
  refresh meets it. Routing falls back to last-writer-wins;
  rejection would not fix the deployment and would only take the gateway
  offline.

  **Cross-snapshot instability under peer churn.** The "last writer" in
  last-writer-wins is determined by the order of healthy peers in the
  merge snapshot (``aggregation_manager.cpp`` iterates ``peers_`` and
  filters via ``is_healthy()``). Two consequences operators should plan
  around:

  - If a colliding peer goes unhealthy between merges, it stops
    claiming the Component. Its declaration is retained and replayed
    after the live peers, but a replay yields a Component a live peer
    contributes (``EntityMerger::set_replay``): it is listed as a
    contributor and what it declared of the Component (Area, tags,
    description, identity) is merged, but it claims no route and sets no
    reachability. Replays of peers that still answer their health check
    are merged before replays of silent ones, so a reachable peer's replay
    is one a silent replay yields to. The remaining peer becomes the new
    last-writer and routing silently flips to it. The request itself
    cannot fail (the dead peer cannot serve it), so this flip is
    required behaviour - but the ``/health.warnings`` entry also
    disappears (only one claimant is left), which hides the routing
    change from a snapshot comparison. Alert on the transition from
    ``warnings`` non-empty to empty, not just on the presence of
    warnings. A Component only silent peers declare stays routed to the
    last of them and is marked unavailable.
  - Insertion order within ``peers_`` is stable across a merge but can
    vary across gateway restarts, so two fresh primaries with the same
    peer list may pick different last-writers. Sticky routing across
    snapshots is intentionally not implemented - it would mask a
    deployment anomaly rather than surface it. Resolve collisions at
    the manifest level instead.

  **Malformed parent_component_id.** ``classify_component_routing``
  validates every ``parent_component_id`` edge before running
  hierarchical-parent detection. Self-parent references, parent IDs not
  present in the merged Component set, and cycles
  (``A -> B -> ... -> A``) are dropped with a diagnostic on
  ``malformed_parent_warnings`` (logged by the aggregation manager via
  ``RCLCPP_WARN``). Affected Components fall back to leaf routing so a
  misconfigured peer cannot mask itself behind a phantom parent.

- **Apps**: Prefix on collision. If a remote App has the same ID as a local one,
  the remote entity's ID is prefixed with ``peername__`` (double underscore
  separator). Apps represent individual ROS 2 nodes with unique behavior - two
  Apps with the same ID from different peers are different entities.

- **Any type, ID held locally by another type**: Prefixed the same way,
  except that a remote Area or Function first merges with a local entity of its
  own type that shares the ID, as above. The
  routing table is keyed by ID alone, so a routing entry for a remote Area,
  Component, Function or App whose ID a local entity of another type holds
  would hand that local entity's requests - writes included - to the peer.
  The remote entity is served as ``peername__<id>`` and routed under that ID
  instead, with the name ``peername__<name>``, cut to
  ``EntityMerger::kMaxServedNameBytes`` (512) bytes at a UTF-8 character
  boundary: the peer's name is bounded only by the text a refresh may read,
  and the served name is copied into every forwarded object that names the
  entity (below). "Local" here is everything already merged when the peer is folded
  in: this gateway's own entities, plugin-provided ones included (they are
  injected before the merge in every discovery mode), and those of every peer
  merged before it. An entity of the same peer merged earlier in the same
  pass counts too (Areas, then Components, Apps, Functions): a peer that
  declares Area ``x`` and Component ``x`` is served as Area ``x`` and
  Component ``peername__x``. Served under one ID, the two would share one
  routing entry, and the classification below, which takes the entries of
  Component IDs out of the table, would take the Area's with them.
  A remote Component whose ID a local Component shares merges as above only
  when no local entity of another type shares it too; otherwise it is
  prefixed rather than merged, because the merged Component's routing entry
  would cover the other entity. Merged Areas and Functions create no routing
  entry and merge regardless.

  A prefixed ID is reserved: it must be free of every ID already merged,
  whatever its type, of every ID the peer itself declares (the peer's own
  ``peername__x`` would otherwise collapse with the one generated for its
  ``x``), and of every ID this merge generated for another remote entity,
  whatever its type: a remote Area ``x`` and a remote Component ``x`` that
  both collide are not both served as ``peername__x`` (the Area, merged first,
  is). Only the same remote entity listed twice gets its ID again. A prefixed
  ID also has to be a valid entity ID (``validate_entity_id``): a peer ID of
  up to 256 characters is valid, and prefixed by ``peername__`` it can be
  longer than that, an ID every request answers with ``400``, so the entity
  would be listed and never addressable (``drop_if_unaddressable``). A remote
  entity whose prefixed ID is taken, or is not a valid entity ID, is not
  served at all, and a warning names it and the reason. The drop is recorded per type, and
  every reference the peer's other entities make to it - a subarea's parent, a
  Component's Area, parent or dependency, an App's Component or dependency, a
  Function's host or dependency - is removed: by the peer's own ID it would
  name the local entity that took its place. An ID a merge generated is never
  merged into, even by an Area or Function: an entity a later peer declares
  under that ID is another entity, and is prefixed in turn. Each rename and
  each drop is logged once, when it first appears, and again only after it has
  gone away and come back.

  **Which peer keeps the bare ID.** The merge compares a peer with everything
  merged before it, and peers that were not read in a pass are merged after
  those that were. The IDs do not follow that order. When a peer is merged
  before one configured earlier, a first pass merges the peers in configured
  order and records the IDs each one adds, bare or prefixed, with their type.
  An ID a peer's entity merges into is not recorded for it: the local side or
  an earlier peer adds it. The merge then reserves against each peer the IDs
  recorded for the peers configured earlier and merged after it
  (``EntityMerger::reserve_ids``). A remote entity of another type under a
  reserved ID, a remote App under a reserved App ID and a remote entity of any
  type under a reserved prefixed ID are prefixed, and an entity whose prefixed
  ID is reserved is dropped. A Component that merges into a Component in
  configured order still does, because a reserved ID of its own type does not
  count as held by another type. Every entity is therefore served under the ID
  the configured order gives it, also while an earlier peer is merged last from
  its retained declaration. While that peer is unreachable, a request for one
  of its entities is not forwarded (``HandlerContext::validate_entity_for_route``
  on ``EntityInfo::available``): its retained Apps and Components answer
  ``504`` but for the lifecycle status (``notReady``), and a retained Area or
  Function is served here from the declaration and from its members, while its
  own collections and every write answer ``504`` (see Health Monitoring). A leaf
  Component a live peer also contributes stays routed to that peer
  (``EntityMerger::set_replay``). Runtime-discovered entities are not retained,
  so a peer that is silent or could not be read in full reserves none of them.
  The order is the one of ``peers_``: static peers in configuration order,
  then discovered peers by the place each was first added in, which a peer
  removed by expiry or a goodbye gets back when it is added again.

  A prefixed entity keeps its references valid: a subarea names its prefixed
  parent, a Component its prefixed Area, parent or dependency, an App its
  prefixed Component, and a Function its prefixed hosts and dependencies.
  A reference a peer entity makes resolves only to an entity that peer
  declared - kept under its own ID, prefixed, or dropped - and one to an ID
  the peer never declared is removed in the merge: a peer Function
  ``diagnostics`` hosting ``admin``, which the peer declares neither as App
  nor as Component, does not group the local App ``admin``. The merge pass
  over a peer reads the peer's IDs off the entities it fetched
  (``EntityMerger::collect_ids``).
  A discovery response the peer answers for it - a forwarded detail, or a
  relationship collection such as an App's ``depends-on`` - comes back in the
  peer's own IDs, and ``validate_entity_for_route`` rewrites it to the IDs it
  is served under here before it is sent (``rewrite_to_served_ids``): the ``id``
  of every object that names its ``type``, of a detail that names none, which
  is of the type its route asked for, and of an item of a relationship
  collection that names no type the walk recognizes (none, one that is not a
  string, one no entity has), which is of the type the relationship lists - an
  App's ``depends-on`` Apps, its ``is-located-on`` Components and its
  ``belongs-to`` Areas, a Component's ``subcomponents`` and ``depends-on``
  Components and its ``hosts`` Apps, an Area's ``subareas`` Areas and its
  ``components`` and ``contains`` Components, a Function's ``hosts`` Apps or
  Components by what the peer declared (``relationship_items``); such an item
  kept the peer's ID while its links were rewritten or removed, and named the
  local namesake, and one whose type cannot be established is removed whole -
  with its ``name``, which takes the
  served one so a forwarded detail names the entity as the listings do -
  every entity URI (the self link, the resource collection links, the
  relationship links, relative or absolute; the ID is read from the path
  alone, and a query or fragment after it is kept as sent), and the
  relationship IDs ``x-medkit`` carries (``parent_area_id``,
  ``parentComponentId``, ``dependsOn``, ``area``, ``component_id``,
  ``hosts``). An entity URI the peer wrote absolute
  (``http://peer:8080/api/v1/apps/x``) is written as a path on this gateway
  (``/api/v1/apps/peer__x``), whether its ID is renamed or kept: the walk reads
  every entity URI as the peer's reference by its ID, so the link has to
  resolve through this gateway. With the peer's authority kept, a renamed
  link reached the peer with an ID it does not know, and a kept one bypassed
  this gateway for a peer a client may not reach, or may not be allowed to
  call. An absolute URI is the peer's entity URI only when its scheme, host
  and port are those of the peer's base URL (``aggregation.peer_urls``, the
  default port of the scheme when none is written); any other absolute URI -
  an external manual, ``https://vendor.example/api/v1/components/ecu/manual``
  - is no entity URI and is left as sent. The ID segment of an entity URI is
  percent-decoded before it is looked up (RFC 3986 makes ``camera%5Fdriver``
  and ``camera_driver`` one ID) and written back decoded; a segment that does
  not decode to a valid entity ID names nothing here and is removed. A reference to an
  entity the merge dropped is removed - the collection item that describes
  it, the link or relationship field that names it, the entry of a list of
  IDs - because by the peer's ID it would name the local entity that took its
  place. So is a reference to an ID the peer never declared: the index holds
  each peer's admitted IDs per type, every entity the peer contributes by the
  ID that peer knows it by, and only those are the peer's to name. A detail of
  the peer's App ``sensor`` linking ``/apps/admin`` names, through this
  gateway, the local ``admin``; the link is removed. The detail itself has to
  describe the entity it was asked for: an ``id`` other than the peer's id for
  it, or a ``type`` other than the route's (a ``type`` that is not a string
  included), is refused with ``502`` (``x-medkit-peer-invalid-response``). The
  ``id`` and ``type`` the peer said go into the message, and into the refresh
  warning of the same check (``detail_mismatch``), through
  ``quote_peer_text``: printable ASCII as sent, every other byte as ``\xHH``,
  cut to ``kMaxQuotedPeerTextBytes`` (256), so a newline in a peer's id cannot
  start a log line of its own. A route is read as the router matched
  it: every route takes one trailing slash (``/?$``), so ``/apps/x/`` is the
  detail of ``x`` and ``/apps/y/depends-on/`` its relationship, rewritten and
  checked as such (``without_route_trailing_slash``). Read as sent, the slash
  made them a resource after the id, and the peer's answer reached the client
  in the peer's IDs. Only
  recorded renames are applied. They come from the
  ``PeerIdIndex`` the refresh builds from the served entities and the merge's
  drops and publishes in the entity cache with the entities
  (``ThreadSafeEntityCache::update_all``). The rewrite reads, for the whole
  body, the snapshot of the generation the request was validated against,
  which ``validate_entity_for_route`` reads with the entity and keeps in
  ``EntityInfo::peer_ids``; so do the fan-outs below. A refresh that lands
  while the peer answers can rename or drop the entity the request named, and
  the newest snapshot would then map the peer's id to the local entity that
  took its place. Each object the walk recognizes as an entity served here
  also takes this gateway's provenance for it, from the same snapshot
  (``PeerIdIndex::provenance``, the ``source`` and sorted ``contributors`` of
  every served entity a peer contributes): the peer writes its own, ``"local"``
  for an entity it declares, which here would name this gateway, and passed
  through, a peer-only Area's detail would read ``["local"]`` while the peer
  answers and ``["peer:<name>"]`` once it is retained. The detail takes both fields, as
  this gateway's own detail serves them; a relationship item takes the ones it
  carries, so it keeps the shape of the route that lists it. Read from the
  snapshot of the request's generation, never from the newest cache: a
  refresh that renamed the entity meanwhile would otherwise attribute the
  peer's entity as the local one that took its id. A rewritten body drops the
  peer's ``ETag``.

  The answer to any other forwarded request - a resource route under any
  method, or a discovery route that did not answer ``200`` - names the
  entities it is about in the peer's IDs too: a trigger created on
  ``peer__x`` comes back from the peer with
  ``event_source: /api/v1/apps/x/triggers/t/events``, which through this
  gateway names the local ``x``. The fields of the SOVD envelope that name an
  entity are rewritten (``rewrite_resource_to_served_ids``), chosen by the
  route - the collection after the entity, the child entity of a nested
  route, and whether an item follows - and no others. A payload is not
  read: a data value, a parameter value, an execution's parameters and
  result, or any other key of a plugin's answer, whatever it holds
  (``href``, ``id``, ``entity_id``):

  - ``/data``: ``x-medkit.entity_id`` and ``x-medkit.aggregation_sources`` of
    the list, ``x-medkit.entity_id`` and ``x-medkit.member_ids`` of each item,
    ``x-medkit.entity_id`` of an item read or written;
  - ``/operations``: ``x-medkit.entity_id`` of the list,
    ``x-medkit.entity_id`` and ``x-medkit.member_ids`` of each item and of the
    ``item`` of a detail; nothing of an execution;
  - ``/configurations``: ``x-medkit.entity_id`` and ``x-medkit.source_ids`` of
    the list, ``x-medkit.source`` of each entry of its
    ``x-medkit.parameters``, and of each item ``x-medkit.source`` with the
    member half of an ``id`` qualified by that source (``<source>:<name>``);
    ``entity_id`` and each ``results`` entry's ``app_id`` of a reset's
    multi-status; ``x-medkit.entity_id``, ``x-medkit.source_app`` and the
    member half of an ``id`` qualified by that member of a value;
  - ``/faults``: ``x-medkit.entity_id`` and ``x-medkit.aggregation_sources``
    of the list, ``bulk_data_uri`` of each ``environment_data.snapshots``
    entry of a fault, a path below the API root;
  - ``/logs``: ``x-medkit.entity_id``, and ``x-medkit.aggregation_sources``
    of the list;
  - ``/triggers``, ``/cyclic-subscriptions``: ``observed_resource`` and
    ``event_source`` of the answer and of each item;
  - ``/scripts``: ``href`` and the ``_links`` values of the answer and of
    each item; nothing of an execution;
  - an error (status 400 or above), on any route: ``parameters.entity_id``,
    ``app_id``, ``component_id``, ``area_id`` and ``function_id`` as IDs of
    that type, ``member_id``, ``source_app`` and the entries of
    ``member_ids`` as member IDs, and ``value`` when ``parameter`` is
    ``resource``, the echo of the entity URI the peer was sent.

  ``x-medkit.entity_id`` names the route entity, the entries of
  ``source_ids`` and ``aggregation_sources`` the route entity or a member. An
  entry that is a node FQN (``/ns/node``, a log or fault source) is passed on
  as sent. A log or fault scope holds an external App's or Component's own id
  but never an Area's or a Function's, so on an Area or Function route an
  entry of the route's id names a member (Component ``x`` in Area ``x``).
  A reference to an entity not served here is removed: the field, or the
  entry of a list. A configuration id a client sends back with a served member
  half (``peer__x:gain``) is sent to the peer with the peer's id for the
  member (``x:gain``, ``configuration_on_peer``), so the id the list names
  addresses the item; the value the peer answers echoes that id, and is named
  by the served member again. Only the member of an Area, a Component or a
  Function routed to that peer is translated: any other half is part of the
  parameter's name (``peer__x:gain`` on the App ``peer__x``). Only a JSON body
  is read, its media type (subtype ``json`` or suffix ``+json``) matched in
  any case, and under ``bulk-data`` only an error, a nested route's included: a
  download is the peer's file, which may itself be JSON. A body past
  the depth or value bound below cannot be parsed and serialized safely, and a
  large or deeply nested ROS message value, an image read, is an answer that
  reaches them. The same fields are read off its text and rewritten there
  (``rewrite_resource_text_to_served_ids``), and its payload is passed on as
  sent: the scan reads only the objects and arrays that lead to those fields
  and skips every other value without descending into it, so a key inside a
  payload is never read as one of them, at any depth. Such a body that is not
  valid JSON, names one of those fields twice, or holds more than the value
  bound in those objects and arrays alone is passed on as sent. A body whose
  rewrite would pass the growth bound below is refused with ``502``. The fan-outs read the member IDs
  off the items they merge (see the member-qualified items below): a dropped
  member, or one the peer never declared, is removed from a data or
  operation item's ``x-medkit.member_ids``, and an item none of whose members
  is served here, or whose id or ``x-medkit.source`` names such a member, is
  left out of the list. The ``Location`` of every forwarded answer is
  translated the same way (``served_entity_uri``), and so is the entity a
  relayed fault event is attributed to (below).

  A request body can name the entity too. The ``resource`` of a trigger or a
  cyclic subscription created on a forwarded entity
  (``POST <entity>/triggers``, ``POST <entity>/cyclic-subscriptions``) is an
  entity URI the peer requires to name the entity of its route: sent as the
  client wrote it, with the ID served here, the peer refuses it
  (``x-medkit-entity-mismatch``). It is sent naming the entity by the ID the
  peer knows it by, as the path is (``path_on_peer``); the rest of the body
  goes as the client sent it.

  The body comes from the peer, so the walk is bounded: a body nested deeper
  than ``kMaxPeerJsonDepth`` (64) levels, or holding more than
  ``kMaxPeerJsonValues`` (1,000,000) values, is judged on its text before it
  is parsed and refused with ``502`` (``x-medkit-peer-invalid-response``,
  naming the bound). It is not passed through untranslated, which would present the
  peer's IDs as this gateway's, and it is never translated in part. No
  discovery response comes anywhere near either bound. The dropped references of
  an array are removed in one pass over it, so the work grows with the length
  of the array and not with its square.

  What the walk writes is bounded as well. It copies a served ID, and with it
  a served name, into each object that names a renamed entity, so a small
  body that names one entity many times grows by that many copies: an 8 MB
  name repeated in 10,000 objects of a valid detail would come to about 78 GB;
  300 of them took the gateway from 150 MB to 7.3 GB. Every replacement is
  charged, before its value is built, by the bytes it adds to the body's JSON
  text (escapes counted), against ``kMaxServedIdRewriteGrowth`` (10 MB, as much
  again as the largest body a peer is read for); a body whose rewrite would
  pass it is refused with ``502`` and not served in part. A rename adds the
  peer's name and a separator to an ID and a name, so a discovery response
  grows by a fraction of its own size.

  Every refusal of an answer the peer did send - a detail of another entity,
  a discovery response past a bound, a rewrite past the growth bound - is ``502``
  ``vendor-error`` with ``vendor_code`` ``x-medkit-peer-invalid-response``.
  ``x-medkit-peer-unavailable`` says nothing answered, which a client retries;
  a refused answer comes back the same on every retry. A forwarded answer over
  the size a peer is read for (10 MB) is not read at all and answers
  ``x-medkit-peer-unavailable``.

The ``EntityMerger::SEPARATOR`` constant (``__``) is used as the prefix
separator. The routing table maps ``entity_id -> peer_name`` for
entities whose runtime state lives on the peer: remote-only Areas and
Functions, leaf Components (remote-only or collision-merged), remote-only
Apps, and every prefixed entity. Hierarchical parent Components are not in the
routing table - they are served locally.

Provenance (``x-medkit.contributors``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Every merged entity carries a ``contributors`` list in its ``x-medkit``
block that names each source which contributed to the merged view. The
list is populated during merge:

- Each local entity is seeded with ``"local"`` before the peer merge loop
  runs.
- ``EntityMerger`` appends ``"peer:<name>"`` on every Area / Component /
  Function collision and on every remote-only addition, without knowing
  yet whether a Component will later be classified as a hierarchical
  parent or a leaf. The classification pass runs afterwards and only
  rewrites the routing table; ``contributors`` reflects the merge
  inputs. Appends are deduplicated, so merging with the same peer twice
  never produces duplicate entries.
- Apps that collide receive only ``"peer:<name>"`` because the
  prefix strategy turns them into distinct entities.
- A discovery response forwarded to the peer that serves the entity carries
  this list too, not the peer's own (``rewrite_to_served_ids``), so the
  detail of a peer-only entity reads the same whether its peer answers or it
  is served from the retained declaration.
- Outputs are sorted with ``"local"`` first (when present) and
  ``"peer:<name>"`` entries alphabetically, so clients and snapshot
  tests can rely on a stable order regardless of peer merge order.

Clients (web UI, MCP, Foxglove, VDA 5050 agent) can use ``contributors``
to distinguish a locally-owned entity from one that came in over
aggregation, and to display which peers participated in a hierarchical
parent's view. In daisy-chain topologies each hop surfaces only its
direct upstream; an operator looking at the top-level aggregator sees
``"peer:<direct_neighbour>"`` and must drill into the neighbour to see
its own contributor list.

Request Routing
---------------

When a request arrives for an entity, ``HandlerContext`` looks the entity up
and reads where it is answered off the entity itself. If the entity is local,
processing continues normally. If it is routed to a peer, the request is
forwarded transparently.

The merge builds the routing table and records each entry on the entity it
belongs to, as ``routed_to``: an Area, App or Function when the peer declared
it alone (its ``source`` is ``peer:<name>``), a Component also when the peer is
merged into it. ``AggregationManager::find_owning_peer`` reads ``routed_to``
and nothing else. The routing table is keyed by ID and published separately
from the entity cache, so a request that consulted it could pair an entity
from one refresh with a routing entry from the next, or with an entry that
belongs to another entity sharing the ID. Read off the entity, the decision is
always that entity's, from the same cache generation. Member dispatch and the
configuration reset read the owner the same way. The table itself is not
published for lookups: keyed by ID alone, it cannot say which entity an entry
belongs to.

The peer prefix is removed from the entity ID segment only: in
``/api/v1/<type>/<id>/...`` the ``<id>`` of an ``areas``, ``components``,
``apps`` or ``functions`` route, and only when the merge gave that ID to a peer
app whose own ID collided with a local one. A peer entity that is really called
``<peer>__x``, and a resource name that starts with ``<peer>__``, reach the peer
unchanged.

Role lists (:doc:`role_lists`) are decided before this step, by the gateway the
client talks to, on its own entity IDs. A request the lists refuse is never
forwarded, and the peer does not have to carry the same lists. For a narrowed
role the data routes check the item against the entity's own data list, as this
gateway holds it, before the request is forwarded.

.. plantuml::
   :caption: Request Routing - Local vs Remote

   @startuml request_routing

   actor Client
   participant "Primary Gateway" as primary
   participant HandlerContext as ctx
   participant AggregationManager as agg
   participant "Peer Gateway" as peer

   Client -> primary : GET /api/v1/components/robot_arm__lidar/data
   primary -> ctx : validate_entity_for_route()
   ctx -> ctx : Look up Component "robot_arm__lidar", read its routed_to
   ctx --> primary : entity found, peer = "robot_arm"

   primary -> agg : forward_request("robot_arm", req, res, path)
   agg -> peer : GET /api/v1/components/lidar/data
   note right
       The entity is named by the id the peer
       knows it by: the rename the merge
       recorded on it (original_id), not the
       spelling of the served id
   end note
   peer --> agg : 200 OK + JSON data
   agg --> primary : Copy response to client
   primary --> Client : 200 OK + JSON data

   == Local Entity ==

   Client -> primary : GET /api/v1/apps/my_node/data
   primary -> ctx : validate_entity_for_route()
   ctx -> ctx : App "my_node" has no routed_to
   ctx --> primary : entity found, local

   primary -> primary : Process locally via DataAccessManager
   primary --> Client : 200 OK + JSON data

   @enduml

Member Dispatch
---------------

The routing table answers "who owns this entity", and for an entity that draws
its resources from members that question has no single answer: an Area, a
merged Function and a hierarchical parent Component all have members on both
sides of the link, which is exactly why they are deliberately absent from the
table. Routing one of them whole would hand the request to one peer and discard
every member the other contributors hold.

A request naming one member is a different question, and it does have a single
answer. ``HandlerContext::dispatch_to_member`` re-addresses such a request to
the member's own entity route - ``/apps/{member}/...`` or
``/components/{member}/...``, by the id that gateway knows the member by - on
the gateway the member is routed to:

.. code-block:: text

   POST /api/v1/functions/vehicle_health/operations/peer_calibration:calibrate/executions
     -> POST /api/v1/apps/peer_calibration/operations/calibrate/executions   (on the peer)

   GET  /api/v1/functions/vehicle_health/data/pressure_sensor:chassis/brakes/pressure
     -> GET  /api/v1/apps/pressure_sensor/data/chassis/brakes/pressure       (on the peer)

   PUT  /api/v1/functions/vehicle_health/configurations/peer_calibration:calibration_offset
     -> PUT  /api/v1/apps/peer_calibration/configurations/calibration_offset (on the peer)

An id with no member half is the same question asked differently, and it has to
have the same answer. Qualification follows ambiguity, so an item a single member
provides keeps its bare id, and that bare id is what the collection hands a
client - it has to reach the owner too, or the most ordinary item in an
aggregating entity is the one that cannot be read. Each collection recovers the
owner from what the tree already records:
``AggregatedOperations::owners_of`` maps the kind and the ROS path of an
operation to the members that own it (more than one when members on two
gateways each run one at that path; a service and an action at one path are two
operations, with owners of their own), and ``AggregatedData::owners_by_topic`` maps a topic path to the
members that provide it. The listing, the per-entity OpenAPI document
(``http::operation_item_ids``) and the execution read every owner of a path, so
each member's copy is listed, documented and run under its qualified id. The
dispatch is then identical:

.. code-block:: text

   GET  /api/v1/functions/vehicle_health/data/chassis%2Fbrakes%2Fpressure
     -> GET  /api/v1/apps/pressure_sensor/data/chassis/brakes/pressure       (on the peer)

A topic differs from an operation in having a LIST of owners, because one topic
that a member publishes and another subscribes to is one item. That list settles
where, not how many: an owner this gateway runs means the topic is on this graph
and is sampled here; owners all on one peer mean the topic is on that peer, and
any one of them addresses it there; owners spread across gateways mean the bare
id names no single place, and the local graph answers it as it always did.

A member half a peer supplied is read through the collision rename before it
means anything here. A peer describes its own tree in its own names, and an App
whose id collided with a local one was merged under ``<peer>__<id>``, so the
name the peer sends names the LOCAL leaf on this gateway. ``fan_out_get``
therefore records the peer each item came from in
``FanOutResult::item_peers``, and ``served_member_id`` resolves that name
against the rename the merge recorded: the cached entity under
``<peer>__<id>`` counts only when it is that peer's and was renamed from
``<id>``, so a peer's own entity whose id merely reads like a prefix is never
taken for one. An item arriving through the
fan-out is re-attributed to the id the merge gave its owner, in
``x-medkit.member_ids``, in ``x-medkit.source`` and in the member half of the
item id, before any of it is offered to a client. Read verbatim instead, the
peer's item is attributed to a member that does not own it, the collection
offers one id for two operations, and the peer's copy is not addressable
through the aggregate at all - and a request for it reaches the local member
instead: the peer's configuration ``x:gain``, for a peer App ``x`` served here
as ``peer__x``, was resolved by ``address_parameter`` to the local ``x``, and a
``PUT`` to it changed the local parameter. The member half of an id is the
text before its first colon, read as a member only when it can be an entity id
(``served_member_qualified_id``), which is how ``address_parameter`` and
``address_data_item`` read it here; an item whose member half or source names a
member the merge dropped, or one the peer never declared, is left out, because
no id here addresses it. A peer whose side of the entity has one node lists its
configurations bare, with no source (``make_meta_item``), whatever colons a
name holds (ROS 2 accepts ``ns:gain`` as a parameter name), and a bare id is
served by the local nodes here. The peer names the owner of each parameter in
the ``x-medkit.parameters`` of its answer (``x-medkit.source``, an App), so such
an item is qualified with that App by the id it is served under here
(``<app>:gain``, its source set to it), which ``address_parameter`` dispatches
to the peer. The peer counts nodes, not Apps: an App of its side that runs no
node (no ROS binding) leaves the parameters bare. An answer with no
``x-medkit.parameters`` is not a Medkit gateway's; its item is qualified with
the one App that peer contributes to the entity, the Components of a merged
Area or Component not counted. An item placed neither way - no owner named, an
owner not served here, or a peer with no ``x-medkit.parameters`` and more than
one App - is left out and named in ``x-medkit.peer_dropped_items``. ``/data``, ``/operations``
and ``/configurations`` are the collections whose items carry member ids. A log entry names its node by
ROS FQN and a fault its code and the FQNs that reported it, so ``/logs`` and
``/faults`` items carry none; bulk data, triggers, cyclic subscriptions,
scripts and updates are not fanned out: a request for an entity a peer owns is
forwarded to it whole, and one for any other entity is served here.

Each collection keeps its own id scheme and each hands the same two halves to
the dispatch. ``/data`` and ``/operations`` qualify only an ambiguous id and
carry ``x-medkit.member_ids``; ``/configurations`` qualifies every id on a
multi-node entity as ``<app_id>:<param_name>`` and carries
``x-medkit.source``. What the two schemes agree on is what the dispatch needs:
the member half is an entity id, and the item half is the id the member's own
route uses. Nothing on the owning gateway is aggregating, so the item half is
sent bare - a parameter as its plain name, a topic as its plain path.

Which half is which is decided from the entity's MEMBER SET, not from the number
of ROS nodes the local walk resolves for the entity. The two answer different
questions. A member another gateway runs announces no ROS binding, so it
contributes no node here: the node count measures how much of the entity is
local, and reading an id from it refuses the qualified form on exactly the two
deployments that need it most - an aggregator that runs no node of its own,
where the count is zero, and a gateway running one node beside peer-owned
members, where the count is one. The member set includes what the peers
contributed, so it says the same thing on every deployment.

A prefix that names no member is part of the parameter name. That is what makes
the rule self-protecting: a parameter whose own name contains a colon stays
addressable, and no id that resolves today moves, because a split only happens
where the prefix matches a real member. An entity's own id is not a member half
of itself - it separates nothing - and a member half with an empty item after it
is not one either, since one path segment shorter is the member's configurations
COLLECTION and answering there would hand a list to a caller that asked for one
value.

An operation's item half is its short name, except where the member carrying it
exposes that short name at more than one ROS path. There the member half names
one member for both copies and cannot separate them, so the item half is the
ROS path with its leading slash stripped - and it stays that on the member's own
route too, because the member has the same two operations under the same short
name:

.. code-block:: text

   POST /api/v1/components/vehicle-ecu/operations/dual_calibration:testrig/dual/left/calibrate/executions
     -> POST /api/v1/apps/dual_calibration/operations/testrig/dual/left/calibrate/executions

The executions of an operation are addressed the same way, and dispatched for
the same reason. A goal lives on the gateway that sent it - the one the ``POST``
was dispatched to - so listing it has to reach that gateway too:

.. code-block:: text

   GET /api/v1/functions/vehicle_health/operations/peer_long_calibration:long_calibration/executions
     -> GET /api/v1/apps/peer_long_calibration/operations/long_calibration/executions

Answering that from the aggregator's own goal tracking returns an empty
collection for goals that exist, which reads as "this operation has never been
run".

A start can also name an operation the cache does not hold yet. The listing
reads the peers live (the fan-out), so it offers a peer member's operation from
the moment that peer lists it, and the cache holds it only after the next
refresh. A ``POST`` through a grouping that the cache does not resolve
therefore goes to a member as a fallback. A qualified id goes to the member it
names, unless the cache already holds an operation of that item name under that
member: its own, or one of an App the named Component hosts. A bare id goes to
the one member the peers list it under, read by one fan-out of the grouping's
operations made only on that miss (``live_peer_operations``), and not made
for a request with ``X-Medkit-No-Fan-Out``. A bare id the cache resolves is
started from the cache, even when a peer has listed another copy since the last
refresh: the peers are read on a miss only. Two members
listing the bare id get the ``400`` the cache gives an ambiguous id, built by
the same ``refuse_if_ambiguous``, two members at one ROS path on two gateways
included, as each member's copy is kept; none gets the local ``404``. A peer
the read did not hear from - unhealthy and not asked, or asked and failed - may
list the id too, so the start is ``504 not-responding`` naming it in
``failed_peers``, and nothing is started. A member half
followed by nothing is no member half and is never forwarded. The member
answers for itself, its ``404`` included.

Each goal a grouping forwards is recorded with the member it went to
(``OperationManager::record_forwarded_goal``, the id read from the ``202`` the
member answered; at most ``kMaxForwardedGoals`` are kept, the oldest dropped
first). The goal lives on the member's gateway, so the record only routes, and a
follow-up of the goal goes where its record says before the cache is asked
(``dispatch_execution_to_owner``): the execution id names that one goal, while
the cache may list its operation id under no member once the action's server
goes, under two once a second member carries the bare id, or under another
member once the id moved. A record also keeps the qualified ids of the entity
that forwarded the goal: a Component that lost its last App aggregates nothing,
and its follow-ups and its list by a qualified id are still parsed as a
grouping's. The list by a bare id is the list of one operation, so while two
members carry the id it is refused as the start is, and each member's goals are
listed under its qualified id. The record also holds where the member is served
on its peer: the route the start was forwarded on, which
``HandlerContext::dispatch_to_member`` hands back with the member it read, so a
member that left the cache before its peer answered the start is still
recorded with its route. A runtime peer's App leaves this gateway's cache with its node while
the peer still tracks the goal, so a follow-up by the bare id, or by the
qualified id naming that member, and the list by either go to that route
(``dispatch_to_peer_route``) once the cache no longer holds the member.

Every verb that takes one of those execution ids back resolves it the same way,
for the same reason - ``GET`` for its status, ``PUT`` to apply a capability and
``DELETE`` to cancel:

.. code-block:: text

   GET /api/v1/functions/vehicle_health/operations/peer_long_calibration:long_calibration/executions/{exec}
     -> GET /api/v1/apps/peer_long_calibration/operations/long_calibration/executions/{exec}

An entity routed whole to a peer - a peer's own App, a Component the peer
contributes as a leaf - is that peer's, and so are its executions: their
status, stop and cancel are forwarded to it whole, as its start was and as
every other route of the entity is (``validate_entity_for_route``), without
reading this gateway's cached operations. Resolving them from the cache
instead found no owner for an operation the cache does not list - a plugin
operation with no ROS path, one the peer added since the last refresh - and
answered a local ``404`` for an execution the start had just created on the
peer. The cached operations pick the owner only on a grouping entity, whose
member holds the execution. The entity is the one the route names, looked up
by the route's type: an Area and a Function may share an id (a namespace
Function beside a manifest Area of that name), and by id alone a Function's
follow-up was resolved against the Area and dispatched to the Area's peer
member. There, an id the cache does not resolve, as once the operation's
server is gone, still goes to the member that holds the execution: the member a
qualified id names, or for a bare id the member recorded when the grouping
forwarded the start (``OperationManager::get_forwarded_goal``). Any other id
that does not resolve to exactly
one owned operation is left to the local path, which finds the goal by the
execution id and answers it only through the entity it was started through,
by type and id, or through the member a qualified id names, by its own type
and id, and only under an id naming its own operation: an execution started
through the Area answers ``404`` through the Function that shares its id, and
under ``operations/missing`` or another operation of the Area. The operation
is the goal's own action and the member a qualified id has to name is the
owner recorded when the goal was sent, so neither depends on what the cache
lists once the action's server has gone. Resolving is how the owning gateway
is found, not a second place for these routes to refuse a request. So a
locally-owned execution is answered here exactly as before, and an id naming no
goal gets the same ``404`` it always did.

The list of an operation the cache does not resolve answers the goals tracked
here that these routes answer under its id (``tracked_executions`` reads each
goal as ``owned_goal`` does), so it answers while the item routes do. It does
so before refusing a member half the entity no longer has - in runtime
discovery an App leaves the cache with its node - and for an entity the cache no
longer holds at all, also while an entity of another type holds its id, which
the route refuses as the wrong type. A qualified id still goes to the member it names, and a
bare id goes to the one member the grouping forwarded goals under it to when no
goal under it is tracked here.

The peer's ``Location`` header is carried back through the forward, because it
is the only address of a resource that lives on the other side. The peer builds
it from the route it received, which names the member by the peer's own id, so
the id is translated to the one this gateway serves the member under
(``served_entity_uri``, read against the index of the generation the forward
was resolved in) before it is passed on: for a member renamed on collision the
peer's id names the local namesake here, and a client following the
``Location`` of an async execution or a lock would ask the wrong entity. The
same applies to every forwarded request, a member dispatched through a
grouping entity or an entity forwarded whole, and a ``Location`` naming an
entity this gateway does not serve is removed. A ``Location`` the peer wrote
absolute on its own base URL (``http://peer:8080/api/v1/...``) is passed on as
a path on this gateway (``/api/v1/...``), renamed or not: with the peer's
authority and the served id it reached the peer with an id the peer does not
know, and with the peer's own id it went round this gateway, to a peer a client
may not reach. One on another host or port is no entity URI of the peer's and
is passed on as sent. The id is read percent-decoded: a peer that writes
``/apps/camera%5Fdriver/...`` for its ``camera_driver`` gets the ``Location``
passed on as ``/apps/camera_driver/...``; read undecoded, the id names no
entity the peer declared, and the only address of the execution would be
removed.

The member's own gateway is the only one that can answer: the ROS service, the
topic and the parameter behind the id exist on its graph and nowhere else. What
this gateway holds for a peer-owned member is a declaration, which is why the
local walk's record of "does this member provide this item" is consulted only
once the member is known to be served here. What that declaration carries is
whatever the peer last reported - the topics and operations it has, and no node
FQN to ask for a parameter - so a member whose report has not arrived yet, or
whose parameters were never in it, would have every one of its items read as a
miss.

The order inside ``dispatch_to_member`` is load-bearing:

1. **Reachability, before anything is sent.** A member retained while its
   gateway is silent is answered from what it declared: ``504`` with the SOVD
   code ``not-responding``, naming the member. Forwarding to a dead peer instead
   produces a socket failure dressed as ``502``, which reports this gateway as
   broken rather than the link as down.
2. **Ownership.** No routing entry means this gateway owns the member and the
   handler carries on.
3. **Addressing.** The member arrives as a type and an id (``MemberRef``) and
   is looked up in the cache as that type, which decides the collection its
   route lives under. An App and a Component may share an id, so the id alone
   names no member: each owner record carries the type
   (``AggregatedOperations::owners_of``, ``source_types`` beside
   ``source_ids``, ``ThreadSafeEntityCache::get_members``), and so does every
   reachability check (``HandlerContext::is_member_available``, and the
   ``available`` an ``EntityInfo`` reads off the entity it found). A member half
   on the wire carries only an id; it is resolved against the entity's typed
   members, an App winning over a Component that shares its id, because a topic
   and a parameter belong to an App. The entity a resource route names is
   looked up the same way, as the route's type: an Area and a Function may share
   an id, and ``get_entity_data`` / ``get_entity_configurations`` by id alone
   served the Function's data and configurations route the Area's members. The
   cache has no lookup by id alone any more: every one names the type. The same
   holds for locks, cyclic subscriptions and their samplers, and a plugin's
   ownership of an entity, which are all keyed by type and id.
4. **Forward.** ``AggregationManager::forward_request`` is called with the
   built path. The overload taking an explicit target applies the same
   ``/api/v1/`` SSRF guard and the same ``<peer>__`` prefix rewrite to that path
   as the two-argument form applies to the incoming one - the target is
   assembled from client-supplied ids and is exactly as untrusted.

Reset-all, ``DELETE /{entity}/configurations``, is not a member-qualified
request and does not go through this dispatch: it names no member, and its
members can sit on several gateways at once, so there is no single owner to hand
it to. This gateway resets what it runs, by calling the parameter services on
its own ROS graph. A member owned by a peer is therefore not reset, and the
response says so rather than implying otherwise - ``207`` with that member named
and its owning gateway named with it, instead of a ``204`` that would report a
reset of parameters the entity lists and this request never touched.

The wire is committed by the forward, so the handler returns
``HandlerContext::forwarded_sentinel_error()``: the typed router recognises the
``x-medkit-internal-forwarded`` code and renders nothing, the same channel the
remote-entity branch of ``validate_entity_for_route`` uses.

The target is the member's own route on the gateway that owns it, and there that
entity is local, so the receiving gateway serves it and does not forward it again.
A ``X-Medkit-No-Fan-Out`` header on the incoming request is propagated but does
not suppress the dispatch: suppression bounds collection fan-out, while a
member-qualified request names its owner.

Gateways that aggregate each other break that: each can route an entity to the
other. So every forward (``AggregationManager::forward_request``) carries the
instance ids of the gateways it passed through in ``X-Medkit-Fan-Out-Visited``,
the header the global fault list uses. A gateway that finds its own id there, the
id of the peer it would send the request to, or ``kMaxFanOutVisited`` ids,
answers ``508`` ``x-medkit-peer-loop`` and does not forward. The peer's id is
checked before sending because every worker of that peer may be waiting on this
gateway: a request queued there would wait until the forward timeout. A peer
whose id is not known yet (no health check answered) is caught when the request
reaches it. A peer fetch that reads an entity's resources and gets this ``508``
treats the entity as unreachable (``kEntityUnreachable``): the entity is kept
without them, and the rest of the peer is merged.

**Entity collection endpoints** (``GET /api/v1/areas``, ``/components``,
``/apps``, ``/functions``) serve from the local entity cache, which is
populated during periodic cache refresh cycles that fetch entities from all
healthy peers.

.. _aggregation-fan-out:

**Per-entity resource collections** (data, operations, faults, configurations,
logs) use real-time **fan-out** via ``fan_out_get()``, reached through the
``merge_peer_items()`` / ``fan_out_collection()`` helpers in
``fan_out_helpers.hpp``: the primary gateway sends the same request to all
healthy peers, collects the responses, and merges the ``items`` arrays. If some
peers fail, the response body includes ``x-medkit.partial: true`` and
``x-medkit.failed_peers``. A peer marked unhealthy is not asked, and it is a
failed peer with reason ``unreachable``: a fan-out never answers complete
while it left out a peer it should have asked. Fan-out requests carry an ``X-Medkit-No-Fan-Out``
header, and both helpers return early when the incoming request has it, so a
peer that aggregates back never fans out a second time. These routes and the
global fault list below are the ones that declare the header in the OpenAPI
document (``RouteEntry::fan_out_aware()``).

**The global fault list** (``GET /api/v1/faults``) fans out as well, but it
cannot stop at the first peer. There is no routing table behind it: in a chain
A -> B -> C the only way A lists C's faults is for B to ask C. So
``FaultHandlers::list_all_faults`` (and ``PluginContext::list_all_faults``,
which calls the same route on the peers) sends ``X-Medkit-Fan-Out-Visited``
next to ``X-Medkit-No-Fan-Out``. The header carries the instance ids of the
gateways the request has passed through. Each ``AggregationManager`` generates
its id at startup, because a peer name is what the aggregator calls a peer and
a gateway cannot recognise itself by it. It publishes the id as
``x-medkit-instance-id`` on ``/health``, and ``PeerClient::check_health``
records each peer's. ``plan_global_fault_fan_out()`` in ``fan_out_helpers.hpp``
reads the request:

- No visited path and no ``X-Medkit-No-Fan-Out``: a client request. Answer
  locally and fan out with the path set to this gateway's id.
- Visited path that does not name this gateway: answer locally and fan out
  with this gateway's id added. ``X-Medkit-No-Fan-Out`` is ignored here,
  because ``fan_out_get()`` puts it on every peer request.
- Visited path that names this gateway: the request came back round a loop.
  Answer ``200`` with an empty list, since this gateway's faults are already
  in the answer the first pass is building.
- A path of 16 ids, or one holding an id longer than 64 characters: answer
  locally, do not extend it, and report every peer as failed, with reason
  ``too-deep`` or, for a peer marked unhealthy, ``unreachable``, so a truncated
  list is not reported complete.
- ``X-Medkit-No-Fan-Out`` alone: answer locally only. That is a client opting
  out, or a gateway that predates the visited path.

``fan_out_get()`` does not send the request to a peer whose recorded id is on
the path. Two gateways that aggregate each other therefore do not ask each
other twice: A asks B with ``[A]``, and B asks only its other peers. This
matters for more than latency. A is holding a worker while it waits for B, so
a request sent back to A could only be answered once another of A's workers
is free. Under as many concurrent requests as A has workers, none would be,
and every one would wait for the peer timeout. The empty answer for a gateway
that finds itself on the path covers a peer whose id is not known yet (before
its first health check) or one that predates the id.

A peer that answers partial makes the result partial too. Its failed peers are
named ``<peer>/<its peer>`` with the reason it gave, so a dead gateway at the
end of a chain shows up at the head. The peer writes that list, so one answer
contributes each name once and at most ``kMaxNestedPeerFailures`` (1024)
names, and their reasons are read in one pass over its ``peer_failures``, the
first entry naming a peer giving its reason; matching each name against every
entry made the work grow with the square of what the peer sent. Every entry
copies its reason, so a name repeated with one long reason multiplied the
body: a name past ``kMaxNestedPeerNameLength`` (1024 bytes) is not listed, a
reason past ``kMaxNestedPeerReasonLength`` (64 bytes) reads ``unreachable``,
and the entries stop before they add more than ``kMaxNestedPeerFailureBytes``
(64 KiB). ``x-medkit.count`` is the length of the merged ``items``.

The path does not deduplicate a gateway reached over two different routes in
the same request (A -> B -> C plus A -> C): C answers both, as it did before.

**Target-filtered fan-out.** For per-entity paths, ``merge_peer_items()``
and ``fan_out_collection()`` ask only the peers the handler passes them: the
``EntityInfo::peer_targets`` of the entity the request was validated against,
which ``HandlerContext::get_entity_info`` reads off that cached entity's
``contributors`` (``peer_targets_of``, stripping the ``"peer:"`` prefix). The
list is passed as a filter to ``fan_out_get()``. Requests reach only those
peers; non-contributors are never queried so they cannot appear in
``failed_peers``. The ROS 2 fault listing (``list_entity_faults``) reads the
entity's type and contributors off one copy of the entity the same way.

Read off the entity, the targets come from the same cache generation the
request was validated against. A table rebuilt by the merge and published
before the cache would, for the length of a refresh, name the peers of the
next generation's entity for this generation's - including a peer asked
about, and handed the caller's credential for, an entity that is still local
here. The contributors cover remote leaves (the merge names the peer a routed
entity is forwarded to), collision-renamed peer-only entities, and merged
Areas/Functions and hierarchical parent Components, which are deliberately
absent from the routing table. The id-keyed routing table is not consulted: an
App and an Area can share an id, and the peer contributing one has nothing to
say about the other.

When the resolved list is empty (local-only entity), fan-out is skipped:
no peer hosts the entity, so hitting peers would only produce spurious
``partial: true`` / ``failed_peers``. A targeted peer that answers ``404``
with ``entity-not-found`` - one that stopped holding the entity since the
tables were built - contributes nothing and is not counted as failed either
(``PeerFailureKind::kEntityNotFound``). Global endpoints (paths with no
entity id, e.g. ``GET /api/v1/faults``) pass a ``nullptr`` filter and keep
fan-out-to-every-peer behavior.

Each targeted peer is asked about the entity by the id it knows it by
(``PeerTarget::id``, from ``peer_entity_id``): an entity the merge renamed is
known to its peer by ``original_id``, every other contributor by the served id.
A grouping Component prefixed on collision and kept local by the
classification would otherwise be asked for as ``<peer>__<id>``, an id the peer
holds nothing under, and its ``404`` would read as an empty answer. The rename
is read off the entity, never off the spelling of the served id. The same
holds for a request forwarded whole (``validate_entity_for_route``) and for one
re-addressed to a member (``dispatch_to_member``): ``forward_request`` sends the
path it is given.

``CorePluginContext::list_entity_faults``, behind the ROS 2
``list_entity_faults`` service, applies the same rule. It asks only the peers
the cached entity names among its ``contributors``, each by the id it knows the
entity by. An entity only this gateway holds asks no peer and logs no partial
fan-out. The service has no inbound HTTP credential to forward, so each peer is
asked with this gateway's own (``aggregation.peer_auth_header``) when one is
configured.

Entities freshly announced on a peer but not yet reflected in the local
routing/contributor tables (a brief window between discovery cycles) are
treated as local-only: their per-entity fan-out is deferred until the
next cycle rebuilds the tables. This is a deliberate trade-off against
re-enabling the spurious ``partial: true`` path.

.. warning::

   Fan-out is synchronous on the httplib handler thread. Each request blocks
   for up to ``timeout_ms`` (default 2000ms) waiting for the slowest healthy
   peer (parallel via ``std::async``, so max-not-sum across peers). A peer
   marked unhealthy is not asked, so a request does not wait for an outage the
   health checks have found. During the window between a peer going down and
   the next health check cycle, handler threads can block. Under concurrent load, this could exhaust httplib's thread
   pool. Consider reducing ``aggregation.timeout_ms`` for deployments with many
   per-entity fan-out consumers.

Peer Discovery
--------------

Peers can be configured statically in the YAML config or discovered
automatically via mDNS.

Static Peers
~~~~~~~~~~~~

Configure peers directly in ``gateway_params.yaml`` using parallel arrays:

.. code-block:: yaml

   aggregation:
     enabled: true
     peer_urls: ["http://192.168.1.10:8080", "http://192.168.1.11:8080"]
     peer_names: ["arm_controller", "base_platform"]

Static peers are always present in the peer list regardless of mDNS settings.

mDNS Auto-Discovery
~~~~~~~~~~~~~~~~~~~~

``MdnsDiscovery`` uses multicast DNS (via the ``mjansson/mdns`` header-only C
library) to announce and discover gateway instances on the local network.

- **Announce**: A background thread responds to mDNS queries for the configured
  service type (default: ``_medkit._tcp.local``). Other gateways on the network
  discover this instance automatically. The SRV record carries the port the REST
  API is bound to: ``GatewayNode`` binds before it starts the announcement, so
  with ``server.port`` 0 it is the port the kernel picked.

- **Browse**: A background thread periodically sends mDNS queries and processes
  responses. When a new peer is found, ``AggregationManager::add_discovered_peer()``
  is called. When a peer sends a goodbye, ``remove_discovered_peer()`` is called.

mDNS discovery works alongside static peers. A gateway can have both static
and dynamically discovered peers.

Health Monitoring
~~~~~~~~~~~~~~~~~

``AggregationManager`` calls ``check_all_health()`` during each entity cache
refresh cycle. Refresh is primarily driven by rclcpp graph events (polled
every 100 ms), with ``refresh_interval_ms`` (default: 30000 ms) providing a
safety backstop for the case a graph event is missed. Each ``PeerClient``
GETs ``/api/v1/health`` on its peer. A ``/health`` that fails is asked once
more at once, and only a second failure in a row counts: a peer with every
worker busy answers one ``/health`` late, and that one miss would drop a live
peer from every fan-out until the next refresh. If the health check fails, the
peer is marked unhealthy and not fetched. A fan-out does not ask it either, and
names it in ``failed_peers`` with reason ``unreachable``, as the entity refresh
records it unreachable.

When a peer recovers (health check succeeds again), it is automatically
re-included: the next refresh fetches it like any other healthy peer, and since
a retained declaration is replayed only for a peer that could not be read that
cycle, the live answer replaces the retained one wholesale rather than being
merged beside it. ``x-medkit.available`` therefore clears on that same refresh,
and the entities the peer only discovered at runtime - dropped while it was
silent - are merged again with it. ``x-medkit.is_online`` is read off the wire
as the peer's own account of an App, not as a statement about the link, so an
App on a gateway that has just restarted stays ``false`` for however many
refreshes that gateway needs to relink its ROS graph, and then turns true.

``PeerClient::fetch_entities()`` reads a peer over several requests and either
describes it whole or reports failure: a dead connection, a status a route has
no other meaning for, an oversized body, a body nested deeper than
``kMaxPeerJsonDepth`` (64) levels or holding more than ``kMaxPeerJsonValues``
(1,000,000) values, a request still unanswered at its deadline, unparsable
JSON or a field of the wrong type on any of them, a detail that describes
another entity than the list named (``detail_mismatch``: another ``id``, or a
``type`` other than the collection's - a detail replaces the listed entity, so
a peer listing ``sensor`` and describing ``ecu`` would be served as ``ecu``),
or a refresh keeping more of the peer than ``FetchBudget`` allows (see Refresh
Size Limits), fails
the fetch, because a picture missing a branch is indistinguishable on the wire
from a peer that does not have that branch. Two statuses carry a meaning of
their own: a ``404`` on a nested collection route (``/subareas``,
``/subcomponents``, an app's ``/operations`` or ``/data``) identifies a peer
running a
gateway that predates the route and is reported in
``PeerEntities::absent_routes`` for the caller to log; a ``504`` with error code
``not-responding`` on any route hanging off an entity - its detail, or one of
its nested collections - is the peer reporting that the gateway contributing
that entity has gone quiet, which is what a middle gateway in a chain answers
for an App or Component it is retaining (an Area or Function it retains it
serves itself, with ``available: false``). The entity is kept as the list named it and
marked unavailable, and a nested collection answering that way costs the members
that route carries and nothing else. Read as a failed request instead, one
unreachable member anywhere behind a peer would discard that peer's whole
picture on every refresh, and the aggregator would go on serving its last
pre-failure view indefinitely. A ``504`` that does not carry
``not-responding`` says nothing about an entity and still fails the fetch.

Two of those requests are made per App: its ``/operations`` and its ``/data``.
Neither collection is ever declared in a manifest - both are discovered from the
ROS graph - so what the peer reports on those routes is the only record of them
this gateway can have, and both records are what addressing is built on. Without
the operations, ambiguity between two members sharing an operation short name
could only be settled by asking at request time, and an answer that depends on
who is reachable is not one a client can rely on. Without the topics, nothing
here maps a peer's topic to the member that provides it, so the bare path a
single-provider topic is listed under resolves to no owner, is served from the
local graph, and is refused as an unknown topic while the member and its gateway
are both healthy. Both requests carry ``X-Medkit-No-Fan-Out``, which keeps the
peer from re-asking ITS peers: each gateway reports what it holds, the hop that
owns an entity is the hop that answers for it, and that is also what makes the
walk terminate.

Each field is read from the key a gateway serves it under. An Area's and a
Component's description come from the top level of the item, their namespace
from ``x-medkit.ros2.namespace``, a Component's node from
``x-medkit.ros2.node``, and a Function's translation id from the top-level
``translation_id``. ``x-medkit.description``, ``x-medkit.namespace``,
``x-medkit.fqn`` and ``translationId`` are still read when the served key is
absent, for a peer that sends a field there. A subarea is read off the
peer's ``/areas/{id}/subareas`` route, which serves its description and tags
the way the top-level ``/areas`` list does, and takes that route's Area as its
parent: the list item names none. The top-level ``/areas`` and ``/components``
lists leave nested entities out, so subareas and subcomponents are read level
by level, each level from the routes of the one above. An id already read is
not read again, so a tree that loops back on itself ends there. The 1000-entity
limit of the collection counts the nested entities with the top-level ones, and
it is checked before each nested entity is taken, before its detail is asked
for: a level is as wide as the peer makes it, so a check once the level was done
let a peer that lists 1000 children under each of 999 parents cost close to a
million requests in one refresh. A subcomponent takes its parent from its
detail, and from the route when the detail names none or cannot be read. A
Function's dependencies come from
the ``_links["depends-on"]`` references its detail serves, each reduced to the
Function id it names and kept once (see Refresh Size Limits).

Availability travels the same way in the other direction. ``x-medkit.available``
is emitted only when false, so absence means reachable, and ``parse_component``,
``parse_app``, ``parse_area`` and ``parse_function`` read it back with a default
of ``true``.
Without that, a chain of three gateways loses the fact at the second hop: an App
still carries ``is_online``, but a Component has no other signal, and the head of
the chain would report an unreachable leaf as reachable. Local retention only
ever sets the flag false and never back to true, so a peer's own statement that
something it holds is unreachable survives being replayed, and where the marking
does apply over a peer's ``available`` it is because the peer itself stopped
answering - the stronger statement, since everything it holds sits behind the
link that is down.
``AggregationManager`` never records a failed fetch as the peer's declaration,
so the last complete one survives; it re-checks that peer's health to decide
whether to replay it marked unavailable (health check failed) or exactly as it
was last read (health check still passes). What it records is the declaration
alone: the entities the peer served with ``x-medkit.source: manifest``, which
``PeerClient`` keeps as ``declared_source`` before it stamps ``peer:<name>``
over ``source``. Every type carries that field on the routes the fetch reads,
an Area on the list, the ``subareas`` items and the detail, so a peer's declared
Areas are retained as its Components, Apps and Functions are.

The marking (``mark_unreachable``) covers all four types, so the tree shows the
current runtime: a retained entity stays and says it cannot be reached. It is
applied twice per refresh, from one source of truth - the reachability the
refresh decided for the peer from its health check (``Reachability``): to the
declaration replayed for an unreachable peer, and, after the merge, to every
entity routed to such a peer. ``EntityMerger`` keeps a merged Area or Function
available when any contributor is, because it is then served from the merged
view, and gives a merged Component the reachability of the peer it merges in last,
because its requests go to that peer (the classification's last-writer-wins), not
the combination of every contributor's; a merged Component the classification makes a parent is served
here and is available again (``serve_here``). ``HandlerContext::validate_entity_for_route`` reads the flag off the
entity it found and never forwards an unavailable one: an Area or a Function is
served here, for ``GET`` and ``HEAD`` only, from the declaration on its discovery
routes (``is_discovery_route``: detail and structure) and from its members on the
collections it serves from them while one of them can be reached
(``has_available_member``) - otherwise ``504 not-responding``, the members' own
answer. For such a collection it also sets ``EntityInfo::member_routes``
(``reachable_peer_member_routes``): each reachable member a peer serves, at the
route that peer serves it under (``peer_route_of_member``), without an App whose
Component goes to the same peer, because the Component's answer holds the Apps
it hosts there. The ``logs``, ``faults``, ``configurations`` and ``operations``
lists ask those routes after the grouping's own contributors
(``plan_member_fan_out``, run by ``run_fan_out`` like the rest of the fan-out),
so a member a live peer serves answers for itself, and a member's peer that
fails is listed in ``failed_peers``. The collections a grouping holds itself
(``is_own_collection_route``: a collection of its type that ``EntityCapabilities``
does not mark aggregated, such as ``triggers`` and ``bulk-data``) and every write
answer ``504`` too: they are
held by the silent peer, and a write carried out here would belong to it without
its knowing once it answers again. An App or a Component answers ``504
not-responding``; and the
lifecycle status read takes the entity back (``RetainedAccess::kServeDeclaration``)
to answer ``notReady``. A middle gateway therefore answers the head's read of a
grouping its silent leaf declared with 200 and ``available: false``, and the
head's refresh of the middle completes.

The same field on a listed ITEM answers for that item's member and for nothing
else. ``/operations`` and ``/data`` hold back the copies their declared tree
carries for peer-owned members and offer them only when the fan-out did not bring
the owner's own copy - keyed on the full ROS path, which is what makes two copies
one item - and whether such a copy is marked unavailable is decided from
the member's reachability - the same reading ``dispatch_to_member`` acts on, so
the listing and the request cannot disagree. A fan-out that produced nothing is
not evidence on its own: it also never runs when no peer contributes the entity,
which is the ordinary shape of a grouping declared on this gateway alone that
hosts a member another gateway runs. Deciding from the fan-out there marks every
peer-owned item of that entity unreachable while its gateway is answering
normally.

The aggregator also publishes its own ``/health`` response with two
additional fields when aggregation is enabled (x-medkit extensions on our
own endpoint, outside the SOVD core contract):

- ``peers`` - array of peer status objects describing each configured or
  discovered peer (URL, name, reachability, last-seen timestamp).
- ``warnings`` - array of operator-actionable aggregation warnings. The
  array is always present (possibly empty) when aggregation is active, so
  clients do not have to differentiate "no warnings" from "aggregation
  disabled" (use ``/.capabilities.aggregation`` in the root endpoint for
  that).

Warning objects carry ``code`` (stable machine-readable identifier,
documented in ``warning_codes.hpp``), ``message`` (human-readable text
including a remediation hint), ``entity_ids`` (SOVD IDs touched by the
anomaly), and ``peer_names`` (peers involved). The only code emitted
today is ``leaf_id_collision`` - see the classification section for the
detection algorithm and the fall-back routing behaviour.

Stream Proxy
~~~~~~~~~~~~

For streaming connections, the ``StreamProxy`` interface provides
transport-agnostic event proxying. The ``SSEStreamProxy`` implementation
connects to a peer's SSE endpoint and relays events back to the primary
gateway's client. Each ``StreamEvent`` carries the ``peer_name`` so the
aggregator can attribute events to their source.

``GET /faults/stream`` on an aggregating gateway uses it. An aggregator runs on
its own ROS domain with its own ``fault_manager``, which no producer reports
to, so a stream fed from the local graph alone is open, valid and silent - and
a silent stream reads to a client exactly like a healthy system. ``GET
/faults`` already fans out; ``PeerFaultRelay`` gives the stream the same
answer.

Lifecycle and the three constraints that shape it:

* **Opened on the first client, closed with the last.** A relayed stream holds
  one SSE client slot on every peer for as long as it is open, and
  ``sse.max_clients`` defaults to 2. An aggregator nobody is watching therefore
  holds none.
* **Reconciled from the streaming loop.** Peers that appear or go away are
  picked up on a later wakeup: the loop wakes on every event and at least once
  per keepalive interval, and reconciliation itself runs at most once a second
  so a burst of events does not become a burst of lock acquisitions. Only the
  first attached client forces it immediately. No timer of its own.
* **Loop suppression is the same mechanism the collections use.** The relay's
  own request carries ``X-Medkit-No-Fan-Out``, and a stream request carrying
  that header is served from the local graph only. Without it a chain of
  aggregating gateways would relay one event round the loop.

Each relayed event goes out under the aggregator's own event id, carrying the
peer's payload with ``x-medkit.peer`` added. The entity the peer attributed
the event to, ``x-medkit.entity_type`` and ``entity_id``, is named by its
peer's ID, and a consumer addresses it here
(``/{entity_type}/{entity_id}/bulk-data/rosbags/{fault_code}``): it is named by
the ID served here, read against the newest peer ID index, and an entity the
merge dropped, or the peer never declared, is taken out of the attribution. **Replay covers this gateway's own
ids only.** Two peers number their events independently, so a ``Last-Event-ID``
cannot address a position in a merged stream; a reconnecting client resumes
from what the aggregator has buffered, not from each peer's own history.
A ``stream_reset`` a peer sends (it restarted, so the relay's cursor was
unknown to it, or the relay fell behind its buffer) is relayed and buffered
like its fault events, with ``x-medkit.peer``. It can reach a client mid-stream or in a later replay, and
its ``reason`` describes the peer's stream: that peer's events were lost, so
re-read ``GET /faults``. Buffering it means a client that reconnects later
still learns of the loss; a stale reset costs one extra re-read.

Deployment Topologies
---------------------

Star Topology
~~~~~~~~~~~~~

One primary gateway aggregates from multiple leaf gateways. Best for robots
with a central controller and peripheral subsystems:

.. code-block:: text

   Client
     |
   Primary (host-A)
    / | \
   B  C  D  (leaf gateways)

Each leaf gateway discovers its own ROS 2 subsystem. The primary merges all
entities and serves a unified view.

Chain Topology
~~~~~~~~~~~~~~

Gateways are chained: A aggregates from B, which aggregates from C. Each
level in the chain sees the merged view of everything downstream:

.. code-block:: text

   Client -> A -> B -> C

Gateway A sees entities from A + B + C. Gateway B sees entities from B + C.
Gateway C sees only its own entities.

This is useful for layered systems where subsystems have their own aggregation
level (e.g., a fleet gateway that aggregates per-robot gateways, which in turn
aggregate per-subsystem gateways).

Containers on Same Host
~~~~~~~~~~~~~~~~~~~~~~~

Multiple ROS 2 subsystems run in separate containers on the same host. Each
container runs its own gateway instance. A host-level gateway aggregates from
all containers via ``localhost`` or Docker network:

.. code-block:: text

   Client
     |
   Host Gateway (port 8080)
    /           \
   Container A   Container B
   (port 8081)   (port 8082)

mDNS discovery handles container-to-container communication automatically
when containers share a network. Static peers work for bridge-networked
containers where mDNS does not cross network boundaries.

Key Classes
-----------

``PeerClient``
    HTTP client for communicating with a single peer gateway. Supports health
    checking, entity fetching, transparent request forwarding (proxy), and
    JSON-parsed responses for fan-out merging. Thread-safe via atomic health
    flag; every call, the health check included, makes its own client.
    ``shutdown()`` sets a flag after which no call against the peer starts,
    and shuts the socket of each per-call client in flight and stops it; a
    client whose ``stop()`` thread cannot start (the thread limit) only has
    its socket shut, which ends its call. A read budget bounds each read,
    not the answer, so a peer sending its answer a byte at a time would hold
    a call for as long as it kept sending; the health check once used a
    shared client that shutdown left alone, and such a peer held the
    refresh, and the executor running it, past SIGTERM. Each request
    therefore runs for at most its deadline, ``request_deadline_ms``
    (``aggregation.request_deadline_ms``, 30 s), and never for less than its
    own connect, write and read budgets added up; the health check's is its
    connect and read budgets added up, each capped at 1 s. Starting a call and
    shutting down are exclusive: a call holds the admission lock shared from
    its check of the flag until its socket exists, and ``shutdown()`` holds it
    exclusively while it stops the clients, so a call is either refused
    (``canceled``) or in flight when its client is stopped. A client stopped
    between two calls of an entity fetch would otherwise dial the next one,
    since cpp-httplib's ``stop()`` only closes the socket of the call in
    progress. ``GatewayNode`` calls
    ``AggregationHost::shutdown()`` from a pre-shutdown callback on its
    context as well as from its destructor (only the first call acts): on
    SIGINT or SIGTERM the destructor runs only after the executor has finished
    the refresh it is in, and a refresh reading peers would keep calling them
    until it had read every one. The constructor's own refresh reads no
    peers: ``main`` keeps the signals blocked until startup is done, so a peer
    fetch run there held a shutdown requested meanwhile for as long as the
    slowest peer took to read. It serves the local entities from the first
    request on, and the first peer merge runs on the executor from a one-shot
    timer as soon as it spins. A merge checks the health of every peer first:
    ``/health`` lists a peer as ``online`` once a check of it passes. It then
    reads each healthy peer, and a peer's entities are served once a merge
    that read the peer completely has finished; until then their ids answer
    ``404``. So while the first read of a peer runs, or while every read of it
    has failed, ``/health`` lists the peer ``online`` and its entities answer
    ``404``.

``PeerCallRegistry``
    The per-call clients in flight against one peer, each with the deadline
    of the request it is making. ``send_capped`` arms a request with its
    deadline before it connects and disarms it when it returns; a reaper
    thread, one per ``PeerClient``, sleeps until the earliest deadline and
    stops the client of a request still running then, as ``stop_all()``
    stops every client at shutdown. The request fails as a timeout naming
    ``aggregation.request_deadline_ms``: a forward answers ``504``, a fan-out
    names the peer ``timeout``, a fetch fails. cpp-httplib's ``stop()``
    takes the client's socket lock, which a request holds while it connects
    and, over TLS, through the whole handshake, whose timeout restarts on
    every fragment the peer sends: a peer that sends its handshake a byte at
    a time holds the ``stop()``, the deadline and shutdown for as long as it
    keeps sending. A request is therefore
    cancelled through its socket first. The socket-options callback hands the
    registry each socket a request creates (``attach_socket``), before
    admission is released; the registry keeps a ``F_DUPFD_CLOEXEC`` duplicate
    until the request ends, so the number stays reserved and a cancel never
    shuts a socket the process reused it for, and cancelling shuts it down,
    which ends the connect, handshake or read without taking any lock of the
    client's. A request that passes its deadline before it has a socket has
    it shut as it is attached. ``stop()`` follows; each one runs on a thread
    of its own with the registry mutex released, and one that waits keeps no
    other request from arming, disarming or being stopped at its own
    deadline. A client is pinned
    while a ``stop()`` of it runs: ``remove()``, before the client is
    destroyed, and ``disarm()``, before its next request, wait for it, so no
    client is freed under a ``stop()`` and no late ``stop()`` lands on the
    next request. ``stop_all()`` shuts every attached socket, then runs the
    stops side by side and returns when the slowest has. When no thread can
    start for a ``stop()`` (the thread limit), the socket shutdown alone ends
    the request: the reaper tries the ``stop()`` again on its next pass, and
    ``stop_all()`` leaves that client with its socket shut. A peer discovered
    over mDNS whose reaper cannot start is not added: the gateway logs a
    warning, and the peer's next announcement tries again. A request cancelled
    before it had a socket is cancelled again every 100 ms until it returns. The SSE relay has no deadline: a
    stream has no last byte.

``PeerResolver``
    The host name of one peer, resolved by this gateway before a call is
    admitted rather than by cpp-httplib inside it. cpp-httplib calls
    ``getaddrinfo`` under the socket lock its ``stop()`` takes, and after the
    admission lock is taken: a resolver that did not answer held the call,
    every ``stop()`` of it, and shutdown's exclusive admission for as long as
    the system resolver retried - ten seconds and more - and a forward to a
    peer whose resolver had gone silent answered after some 12 s, the refresh
    stalled with it, and SIGTERM took 10 s. The lookup runs on a detached
    thread that owns its result, at most one per peer at a time, and a call
    waits for it at most its connect budget (``aggregation.timeout_ms``,
    capped at 1 s); ``PeerClient::ScopedClient`` then points the client at the
    first address, and ``send_capped`` tries the next one when an address
    refuses or does not accept the connection, as cpp-httplib does when it
    resolves the name itself. A name that does not resolve in time makes no
    request: the call fails as the peer being unreachable, naming the host
    and the budget (a forward answers ``502``, a fetch fails, the health check
    counts as failed). A lookup whose thread cannot start (the thread limit)
    fails the call the same way, naming the thread limit rather than the
    name, and the next call starts a lookup again.
    ``shutdown()`` cancels the wait, and an IP address is
    not looked up. ``SSEStreamProxy`` resolves the same way before each
    connect, within its own 5 s connect budget, waiting in 100 ms slices so
    ``close()`` is noticed.

``EntityMerger``
    Stateless merge engine that combines local and remote entity sets using
    type-specific rules (merge by ID for Area/Function/Component, prefix on
    collision for App, prefix for any type whose ID an entity of another type
    holds). Produces a provisional routing table mapping remote
    entity IDs to peer names - the Component entries are later refined by
    ``classify_component_routing``.

``classify_component_routing`` (``aggregation/classification.hpp``)
    Pure free function that takes the fully merged Component set plus the
    per-peer ``PeerClaim`` list and returns a ``ClassifiedRouting`` with
    hierarchical-parent Components removed from the routing table (served
    locally with merged view) and leaves kept. Multi-peer leaf collisions
    surface as ``LeafCollisionWarning`` entries consumed by
    ``/health.warnings``.

``AggregationManager``
    Central coordinator that manages the set of ``PeerClient`` instances, runs
    health checks, maintains the routing table, and provides fan-out and
    forwarding APIs. Thread-safe via ``shared_mutex``.

``MdnsDiscovery``
    Background service for announcing and browsing mDNS services. Runs
    announce and browse threads. Invokes callbacks when peers are found or
    removed.

``StreamProxy`` / ``SSEStreamProxy``
    Transport-agnostic interface for proxying streaming connections to peers.
    ``SSEStreamProxy`` implements SSE-based event relaying with a background
    reader thread that reconnects with exponential backoff.

``PeerFaultRelay``
    Holds one ``SSEStreamProxy`` per healthy peer for as long as a client is
    attached to this gateway's ``/faults/stream``, and hands each event to the
    handler that owns the local replay buffer. Takes its peer list through a
    supplier callback rather than from ``AggregationManager`` directly, because
    it lives in the ROS-neutral core.

``HostInfoProvider``
    Reads local host system info (hostname, OS, architecture) and produces a
    single ``Component`` entity representing the physical host. Used in
    runtime-only discovery to replace synthetic per-namespace Components.

Security Considerations
-----------------------

Multi-instance aggregation introduces an attack surface where a malicious or
compromised peer can inject data into the primary gateway's entity tree. The
following defenses are in place:

Peer URL Validation (mDNS-discovered peers)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``add_discovered_peer()`` rejects URLs that:

- Use a non-HTTP(S) scheme (e.g., ``ftp://``, ``file://``)
- Resolve to loopback, link-local, or unspecified addresses (prevents SSRF to
  localhost services or cloud metadata endpoints like ``169.254.169.254``)
- Point to well-known cloud metadata hostnames (``metadata.google``)

Static peers bypass address validation (loopback is valid for same-host
deployments) but still require HTTP(S) scheme.

TLS Enforcement
~~~~~~~~~~~~~~~

When ``require_tls: true``, peers with ``http://`` URLs are rejected (both
static and discovered). This prevents cleartext communication on untrusted
networks.

Privileged Port Rejection (mDNS)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The mDNS browse callback rejects SRV records with ports below 1024. Privileged
ports are system services (SSH, HTTP, DNS) that should never be SOVD peer
gateways. This prevents rogue mDNS announcements from redirecting requests to
system services.

Entity ID Validation
~~~~~~~~~~~~~~~~~~~~

Entity IDs received from peer JSON responses are validated before being used in
URL paths for detail fetches. IDs must match ``[a-zA-Z0-9_-]{1,256}``. This
prevents path traversal attacks where a malicious peer returns IDs like
``../etc/passwd`` that would be interpolated into HTTP request paths.

Per-Collection Limits
~~~~~~~~~~~~~~~~~~~~~

Each entity collection (areas, components, apps, functions) is limited to 1000
entities per peer, nested subareas and subcomponents included. If a peer
returns more, the entire fetch for that peer is rejected, as soon as the
1001st is read and before any request it would cost. This prevents a
malicious peer from causing excessive HTTP requests via N+1 detail fetches.
No entity is built before it is counted: the items of a list that name a
valid entity id are counted first, a nested item is checked against the
limit before it is parsed, and an item naming no valid id is never built. An
empty object costs the peer three bytes and the gateway a whole entity, so a
list built first and counted after let a body within the size limit allocate
gigabytes.

Response Size Limits
~~~~~~~~~~~~~~~~~~~~

The body of every HTTP response from a peer is limited to 10 MB
(``MAX_PEER_RESPONSE_SIZE``), whatever its status: the health check, every
request of an entity fetch, forwarded requests and fan-out requests. The limit
is enforced while the body arrives (``send_capped`` counts the bytes in its
content receiver and stops the read at the limit), so a peer that sends more
never has more than 10 MB of it buffered here. cpp-httplib's own calls read
the whole body before they return it, which is why none of them is used
against a peer. A response past the limit is rejected: a health check counts
as failed, an entity fetch fails, a forward answers ``502`` and a fan-out
names the peer ``too-large``.

The limit covers the body and nothing else. The status line, the header
fields, the chunk-size lines of a chunked body (with any chunk extension) and
the trailer fields are read by cpp-httplib before the content receiver sees a
byte, and they are not bounded: cpp-httplib 0.14 grows a line for as long as
the peer sends it and keeps every header and trailer field it receives, so a
peer that does not end them grows this gateway's memory for as long as it
keeps sending.

The SSE relay is not covered by the limit either. ``SSEStreamProxy`` reads a
peer's event stream with its own cpp-httplib client and no total limit, since
a stream has no end. It holds at most 1 MB of an event that has not ended
(``kMaxSSEBufferSize``) and drops the connection past that.

Parsed Size Limits
~~~~~~~~~~~~~~~~~~

A body within the size limit can still cost far more once parsed: the JSON
library builds a 16-byte value for every element and member, and every object
and string allocates on top, so a 9 MB list of three million empty objects
parsed to some 0.6 GB. Every body a peer sends is therefore judged on its text
before it is parsed (``judge_peer_json``), in the same scan as its depth: a
body holding more than ``kMaxPeerJsonValues`` (1,000,000) values - array
elements and object members, counted at every level - is refused unparsed,
like one nested deeper than ``kMaxPeerJsonDepth``. The bound is 1000 entities
(``MAX_ENTITIES_PER_COLLECTION``) of 1000 values each; the largest item of a
gateway serving the demo nodes holds about 160 values (a data item with its
message schema), its largest answer about 3000. At the bound a body of the
costliest values, a million empty objects, parses to some 250 MB. The scan
runs wherever a peer body is parsed: every request of an entity fetch, the
health answer (a ``200`` whose body is refused is a failed health check, as an
oversized one is: the peer is unhealthy), a fan-out, the error body of a
``404`` or ``504``, a forwarded discovery response before it is rewritten
(``502`` when refused), and each event the fault stream relays (dropped with
a warning). Text that is not JSON is judged the same way and fails to parse
afterwards; a health answer of that kind keeps counting as a healthy ``200``.

Refresh Size Limits
~~~~~~~~~~~~~~~~~~~

Every answer of a refresh is bounded on its own, but a refresh makes requests
per entity, so the bounds above multiply: 1000 Apps answering 100000
operations each stay inside every one of them and would keep some 100 million
records. ``fetch_entities()`` therefore charges every record it keeps to a
``FetchBudget`` before keeping it - an entity, with the entries of its tags,
hosts, dependencies and identity fields, an operation, a topic an App publishes
or subscribes to - and refuses the fetch past ``MAX_PEER_FETCH_RECORDS``
(250,000) records or ``MAX_PEER_FETCH_TEXT`` (16 MiB) of text in them. A
detail that replaces the entity its list named hands the list's charge back.
One App is also refused past ``MAX_PEER_ENTRIES_PER_APP`` (1000) operations or
data items naming a topic, which bounds its published and subscribed topics to
1000 each, and one Component or Function past ``MAX_PEER_DEPENDENCIES`` (1000)
dependencies. A Function's ``depends-on`` links are kept once each in the order
the peer listed them, with a set beside the list: searching the list for every
link cost the square of its length, in a parse that runs after the request's
deadline is disarmed. So are a Function's hosts and a Component's
``dependsOn`` (``keep_first_of_each``), and the merge emits each served host and
dependency once (``resolve_hosts``, ``resolve_references``): a list names
members, and a member named twice is one member. Kept twice, it is visited
twice by every collection over the entity's members - a Function hosting one
App of 1000 operations 200,000 times, inside the record bound, made the first
``GET /functions/f/operations/docs`` scan those operations 200,000 times under
the cache's shared lock (1.9 s, against 0.06 s for the App alone). The cache
indexes each host once per Function as well, whatever declared it (see the
entity cache's relationship indexes). A refusal is thrown where the bound is reached (``PeerFetchRefused``)
and turned into the fetch's failure, so the refresh for that peer is discarded
whole and its last complete declaration stays, as for an oversized answer. A
gateway serving the demo nodes reports 16 entities, 3 operations and 33 topics
in under 1 kB of text; a peer of 245 Apps with 1000 operations each, just
inside the record bound, took the gateway to about 200 MB.

Request Deadlines
~~~~~~~~~~~~~~~~~

cpp-httplib's timeouts bound each read and write, not an answer, so a peer
that sends a byte inside every read budget holds a request, and whatever waits
on it - a refresh, a client - for as long as it keeps sending. Every request to
a peer therefore has a deadline, ``aggregation.request_deadline_ms`` (30 s), but
never less than its own connect, write and read budgets added up, so no
request is cut before its budgets are spent; the health check's deadline is its
connect and read budgets added up, each capped at 1 s. ``PeerCallRegistry`` stops a request
still running at its deadline (see Key Classes), and the request fails as a
timeout: a forward answers ``504 not-responding``, a fan-out names the peer
``timeout``, an entity fetch fails and the refresh keeps the peer's last
complete declaration, a health check counts as failed. The SSE relay has no
deadline: a stream has no last byte. The deadline is armed once the peer's host
name has resolved, which ``PeerResolver`` bounds by the connect budget (see Key
Classes), so a call runs for at most that budget plus its deadline.

An entity fetch makes a request per entity, one after another: the four lists,
then the subareas of each Area, the detail and subcomponents of each Component,
the operations and data of each App and the detail of each Function. The
refresh waits for it before it publishes this gateway's own entities. An
overloaded ECU that answers every request slowly, each one inside its own
deadline, would delay those entities for the whole read. The fetch therefore has
a deadline of its own (``FetchDeadline``): ``aggregation.fetch_deadline_ms``
(10 s) from its start, plus ``aggregation.fetch_deadline_per_entity_ms`` (5 ms)
for each entity the peer's lists name, added as each list and nested list is
read, because a peer with more entities takes more requests. At the caps (1000
entities of each type) that is 10 s + 20 s. Each request of the fetch is armed
with the shorter of its own deadline and what is left of the fetch, the host
name is resolved within the shorter of the connect budget and what is left, and
no request is made once nothing is left. The fetch then fails like any
incomplete one, with a warning naming the peer, the deadline and both keys: the
peer is not read further this round, its last complete declaration stays, and
the local entities are published on time. Each request opens a new connection.
Measured on an x86 host, a peer at the caps (6004 requests) was read in 5-6.5 s
unthrottled, about 1 ms per request, and in 13 s, about 2 ms per request, with
the peer limited to 0.35 CPU. A peer that needs longer is read whole once either key is raised. The deadline is
wall-clock time, so parsing the answers between requests counts against it too.
It bounds the requests, not the parse of the last answer: a fetch whose last
answer arrives just before the deadline is parsed and kept although that ends
after it.

Per-Peer Entity Limits
~~~~~~~~~~~~~~~~~~~~~~

``fetch_and_merge_peer_entities()`` accepts a ``max_entities_per_peer`` parameter
(default: 10000) that limits the total number of entities from a single peer
across all collections.

Max Discovered Peers
~~~~~~~~~~~~~~~~~~~~

The ``max_discovered_peers`` config (default: 50) limits the number of peers
that can be added via mDNS discovery. Static peers do not count against this
limit.

Discovered Peer Expiry
~~~~~~~~~~~~~~~~~~~~~~

A peer that leaves without an mDNS goodbye is never removed by discovery. Each
refresh, after its health checks, ``AggregationHost::merge_peers`` calls
``AggregationManager::expire_discovered_peers()``, which removes every
discovered peer that has been unhealthy for ``discovered_peer_expiry_ms``
(default: 240000) or longer, with its retained declaration. The time is
counted from the first refresh that finds the peer unhealthy
(``discovered_unhealthy_since_``): at its health check, or when a read of the
peer fails and the health check made after it fails too. A refresh that finds
the peer healthy resets it. A removed peer frees its ``max_discovered_peers``
slot, and is added again when it announces itself again. Static peers are never
removed: the operator named them.

A discovered peer keeps the place it was first added in, by name
(``discovered_place_``): ``add_discovered_peer`` inserts it among the discovered
peers in ``peers_`` by that place, after an expiry and after a goodbye too. The
peer order decides which peer keeps a colliding bare ID, so a peer that comes
back gets its bare IDs back rather than finding them with a peer discovered
after it. A new name takes its place from ``next_discovered_place_``, which only
grows, so it is placed after every listed peer. The map holds at most
``max_discovered_peer_slots`` names (default: 1000, clamped by the gateway node
to ``max_discovered_peers``-100000). With every slot taken, ``forget_newest_unlisted_place``
frees the newest slot no listed peer holds before a new name is added; it walks
``discovered_place_order_`` (the slots by place) from the newest, so it passes
over at most the listed discovered peers. The names seen first, such as the
device's own ECUs that announce at boot, keep their slots for the gateway's
lifetime, and a stream of fresh names cycles through the newest slot.

A read of a peer that is in flight when the peer is removed still completes, and
its result is merged into that refresh. ``remember_declaration`` records it only
while the same ``PeerClient`` is still listed, under the lock that removal takes,
so a removed peer's declaration is never recorded after its removal erased it.

Static Peer Protection
~~~~~~~~~~~~~~~~~~~~~~

``remove_discovered_peer()`` only iterates discovered peers, never static peers.
This prevents a rogue mDNS goodbye message from removing a statically configured
peer by matching its name. It removes the declaration retained for the peer with
it, and only when a discovered peer of that name was removed.

Auth Header Forwarding
~~~~~~~~~~~~~~~~~~~~~~

By default, ``forward_auth`` is ``false`` - the primary gateway does NOT forward
client Authorization headers to peers. This prevents token leakage to untrusted
or mDNS-discovered peers. Enable only when all peers are trusted.

Function Host Remapping
~~~~~~~~~~~~~~~~~~~~~~~

When App ID collision causes prefixing (e.g., ``camera_driver`` becomes
``peer_b__camera_driver``), Function entities that reference the original App ID
in their ``hosts`` list are automatically remapped to use the prefixed ID; a host
naming a prefixed Component is remapped the same way. The remapping reads the
renames ``EntityMerger`` recorded for that peer, never the shape of an ID, so a
peer whose own IDs contain ``__`` keeps them. This
ensures Function host references remain valid after merge. A host the peer
declared neither as App nor as Component is removed here. The other hosts are
not reduced at this point: the one pass at the end of the cache refresh removes
every host that names no served App or Component.
