# ros2_medkit_gateway

HTTP gateway node for the ros2_medkit diagnostics system.

## Overview

The ROS 2 Medkit Gateway exposes ROS 2 system information and data through a RESTful HTTP API. It automatically discovers nodes in the ROS 2 system, organizes them into a SOVD-aligned entity hierarchy (Areas, Components, Apps, Functions), and provides endpoints to query and interact with them.

**Key Features:**
- **Auto-discovery**: Automatically detects ROS 2 nodes and topics. A node the gateway saw running that the ROS graph still lists after its participant left, with no endpoints, is not exposed, and a warning is logged when that starts (see "How long a departed node keeps being listed" in `docs/config/server.rst`)
- **SOVD entity model**: Areas, Components (host-level), Apps (ROS 2 nodes), and Functions (namespace-based logical grouping)
- **REST API**: Standard HTTP/JSON interface
- **Incremental entity cache**: Discovery refresh diffs add/remove/change and performs zero structural allocations in the cache layer at steady state (object-pool backed, fixed capacity reserved at init via `entity_cache.capacity`)
- **Real-time updates**: Configurable cache refresh for up-to-date system state
- **Bulk Data Management**: Upload, download, list, and delete bulk data files (calibration, firmware, etc.)
- **Resource Locking**: SOVD-compliant entity locking with scoped access control, lock breaking, and automatic expiry

## Endpoints

All endpoints are prefixed with `/api/v1` for API versioning.

### Discovery Endpoints

- `GET /api/v1/health` - Health check endpoint (returns healthy status)
- `GET /api/v1/` - Gateway status and version information
- `GET /api/v1/version-info` - SOVD version info (supported SOVD versions and base URIs)
- `GET /api/v1/areas` - List all discovered areas (powertrain, chassis, body, root)
- `GET /api/v1/areas/{area_id}` - Get area capabilities
- `GET /api/v1/areas/{area_id}/subareas` - List sub-areas within an area, each with its description and tags
- `GET /api/v1/areas/{area_id}/contains` - List components contained in an area
- `GET /api/v1/components` - List all discovered components across all areas
- `GET /api/v1/components/{component_id}` - Get component capabilities
- `GET /api/v1/components/{component_id}/subcomponents` - List sub-components
- `GET /api/v1/components/{component_id}/hosts` - List apps hosted on a component
- `GET /api/v1/components/{component_id}/depends-on` - List component dependencies
- `GET /api/v1/areas/{area_id}/components` - List components within a specific area
- `GET /api/v1/apps` - List all discovered apps
- `GET /api/v1/apps/{app_id}` - Get app capabilities
- `GET /api/v1/apps/{app_id}/is-located-on` - Get the component hosting this app
- `GET /api/v1/functions` - List all discovered functions
- `GET /api/v1/functions/{function_id}` - Get function capabilities
- `GET /api/v1/functions/{function_id}/hosts` - List apps grouped by this function

### Component Data Endpoints

- `GET /api/v1/components/{component_id}/data` - Read all topic data from a component
- `GET /api/v1/components/{component_id}/data/{topic_name}` - Read specific topic data from a component
- `PUT /api/v1/components/{component_id}/data/{topic_name}` - Publish data to a topic

### Operations Endpoints (Services & Actions)

- `GET /api/v1/components/{component_id}/operations` - List all services and actions for a component
- `GET /api/v1/components/{component_id}/operations/{operation_id}` - Get operation details
- `POST /api/v1/components/{component_id}/operations/{operation_id}/executions` - Execute operation (call service or send action goal)
- `GET /api/v1/components/{component_id}/operations/{operation_id}/executions` - List all executions for an operation (empty for a service, which leaves no execution resource)
- `GET /api/v1/components/{component_id}/operations/{operation_id}/executions/{execution_id}` - Get execution status
- `DELETE /api/v1/components/{component_id}/operations/{operation_id}/executions/{execution_id}` - Cancel action execution

### Configurations Endpoints (ROS 2 Parameters)

- `GET /api/v1/components/{component_id}/configurations` - List all parameters for a component
- `GET /api/v1/components/{component_id}/configurations/{param}` - Get parameter value
- `PUT /api/v1/components/{component_id}/configurations/{param}` - Set parameter value
- `DELETE /api/v1/components/{component_id}/configurations/{param}` - Reset parameter to default value
- `DELETE /api/v1/components/{component_id}/configurations` - Reset all parameters to default values

A `PUT` converts the JSON value to the type of the parameter's current value, except for a parameter whose
descriptor allows dynamic typing: that one gets the JSON's own type, so the node validates what the client sent.
An array of numbers with a float among them is a `double[]` (`[1, 2.5]`).
An empty array has no type of its own: on such a parameter it keeps a current array type (`byte[]` included) and is
an empty `string[]` otherwise. A JSON `null` answers 400 for every parameter: a ROS parameter has no null value.
A rejection answers 403 only when the descriptor says read-only, else 400 with the node's reason; without a
readable descriptor a reason that says "read-only" answers 403. The same holds for the gateway's own parameters
(`/apps/ros2_medkit_gateway/configurations`), such as the read-only `plugins.<name>.path`.

### Bulk Data Endpoints

- `GET /api/v1/{entity}/{id}/bulk-data` - List bulk-data categories (configured, plus `rosbags` when the fault manager serves them)
- `GET /api/v1/{entity}/{id}/bulk-data/{category}` - List bulk-data items in a category
- `GET /api/v1/{entity}/{id}/bulk-data/{category}/{item_id}` - Download a bulk-data file
- `GET /api/v1/{entity}/{id}/bulk-data/rosbags/{recording_id}/manifest` - Manifest of a rosbag recording: its storage files in order, with size and sha256
- `GET /api/v1/{entity}/{id}/bulk-data/rosbags/{recording_id}/files/{index}` - Download one storage file of a rosbag recording (supports `Range`)
- `POST /api/v1/{entity}/{id}/bulk-data/{category}` - Upload bulk data (components/apps only)
- `DELETE /api/v1/{entity}/{id}/bulk-data/{category}/{item_id}` - Delete bulk data (components/apps only); in `rosbags`, one recording once its faults are cleared or healed

### Logging Endpoints

- `GET /api/v1/components/{component_id}/logs` - Query recent log entries for a component (all its nodes, prefix match)
- `GET /api/v1/apps/{app_id}/logs` - Query recent log entries for a specific app node (exact match)
- `GET /api/v1/components/{component_id}/logs/configuration` - Get log configuration for a component
- `GET /api/v1/apps/{app_id}/logs/configuration` - Get log configuration for an app
- `PUT /api/v1/components/{component_id}/logs/configuration` - Update log configuration for a component
- `PUT /api/v1/apps/{app_id}/logs/configuration` - Update log configuration for an app

### Locking Endpoints

- `POST /api/v1/{components|apps}/{id}/locks` - Acquire a lock on an entity
- `GET /api/v1/{components|apps}/{id}/locks` - List active locks on an entity
- `GET /api/v1/{components|apps}/{id}/locks/{lock_id}` - Get lock details
- `PUT /api/v1/{components|apps}/{id}/locks/{lock_id}` - Extend lock expiration
- `DELETE /api/v1/{components|apps}/{id}/locks/{lock_id}` - Release a lock

### Trigger Endpoints

- `POST /api/v1/{entity}/{id}/triggers` - Create a trigger with conditions
- `GET /api/v1/{entity}/{id}/triggers` - List active triggers
- `GET /api/v1/{entity}/{id}/triggers/{trigger_id}` - Get trigger details
- `PUT /api/v1/{entity}/{id}/triggers/{trigger_id}` - Update trigger conditions
- `DELETE /api/v1/{entity}/{id}/triggers/{trigger_id}` - Delete a trigger
- `GET /api/v1/{entity}/{id}/triggers/{trigger_id}/events` - SSE stream of trigger events. Ids are the trigger's own sequence (random start per run); a stream without `Last-Event-ID` opens with an id-only block, and every open stream gets every event, a `Last-Event-ID` replays the events after it, and lost events (more than the 100 the trigger holds fired before the stream read them, or a `Last-Event-ID` the trigger no longer holds the events after, e.g. after a restart) get a frame whose `error.vendor_code` is `x-medkit-events-lost`. Breaking changes: ids no longer count from 1 per connection, the route reads `Last-Event-ID`, and a frame can carry `error` instead of `payload`.

A fault event reaches a trigger on `/{entity}/{id}/faults` when the record's owner is owned by the
entity, as an app's node FQN, an external app's or external component's bare id, or a path child of
one: the rule by which `GET /{entity}/{id}/faults?status=all` lists the record. Status does not
matter, so clear and heal events are scoped the same way; the payload's `status` is `CLEARED` or
`HEALED`. The rule is the same in every discovery mode and at every level (an area includes its
subareas, a function the apps of the components it hosts). The trigger's condition then decides
whether the event fires. Changes reach the triggers through one gateway-wide queue of up to 10000
changes; past that the oldest change is dropped and logged.

A trigger on `/{entity}/{id}/logs` checks each entry by the rule `GET /{entity}/{id}/logs` lists by: the
logger name is one of the entity's log sources (slash or dot form) and the entry's numeric level is at or above
the entity's `severity_filter`. The check runs when the change is dispatched. The entry a trigger's
`log_settings` writes (the marker) fires no `logs` trigger; `GET /{entity}/{id}/logs` lists it where its
logger name, the trigger's entity id, is one of the entity's log sources. The entries a trigger never sees
(buffer cap, change queue bound, `LogProvider` plugins) and the replay of a restored trigger are listed under
the `logs` collection in the REST API reference.

A plugin that subscribes to `logs` changes through `PluginContext::get_resource_change_notifier()` gets, as
the change's entity id, the one app whose log scope holds the logger (the sources `GET /apps/{id}/logs`
queries), or an empty id when no app or more than one does. The logger name is `context.node` in the change
value. A marker reaches plugins the same way.

### Fault-Trigger Endpoints (threshold rules)

- `GET /api/v1/apps/{app_id}/fault-triggers` - List threshold rules for an app
- `POST /api/v1/apps/{app_id}/fault-triggers` - Create a threshold rule (fires/clears a SOVD fault on value cross)
- `DELETE /api/v1/apps/{app_id}/fault-triggers/{id}` - Delete a rule (clears any fault it asserts)

Two separate collections by design: `/triggers` is the SOVD notification-trigger
CRUD (condition subscriptions delivering SSE events), while `/fault-triggers`
holds server-side threshold rules that raise and clear faults. They share no
schema or store, so the threshold engine is mounted as a sibling instead of
overloading the SOVD `/triggers` contract.

### Scripts Endpoints

- `GET /api/v1/{entity}/{id}/scripts` - List available diagnostic scripts
- `POST /api/v1/{entity}/{id}/scripts` - Upload a new script
- `GET /api/v1/{entity}/{id}/scripts/{script_id}` - Get script details
- `DELETE /api/v1/{entity}/{id}/scripts/{script_id}` - Delete a script
- `POST /api/v1/{entity}/{id}/scripts/{script_id}/executions` - Start script execution
- `GET /api/v1/{entity}/{id}/scripts/{script_id}/executions/{eid}` - Get execution status and output
- `PUT /api/v1/{entity}/{id}/scripts/{script_id}/executions/{eid}` - Send stdin or control signals
- `DELETE /api/v1/{entity}/{id}/scripts/{script_id}/executions/{eid}` - Cancel execution

### API Documentation (OpenAPI)

- `GET /api/v1/docs` - Full OpenAPI 3.1.0 specification
- `GET /api/v1/{entity_path}/docs` - Scoped OpenAPI spec, where `{entity_path}` is any
  entity or resource path (`apps`, `apps/temp_sensor`, `apps/temp_sensor/data`, ...)
- `GET /api/v1/swagger-ui` - Interactive Swagger UI (requires build with `-DENABLE_SWAGGER_UI=ON`)

Both `/docs` routes are described in the document they serve. So are the routes a
loaded plugin mounts, provided it exports `describe_plugin_routes`; those carry
`x-medkit-plugin-served: true`.

### Status and Lifecycle Endpoints

- `GET /api/v1/apps/{app_id}/status` - Read app lifecycle status (`ready` or `notReady`)
- `PUT /api/v1/apps/{app_id}/status/start` - Request app start transition
- `PUT /api/v1/apps/{app_id}/status/restart` - Request controlled app restart
- `PUT /api/v1/apps/{app_id}/status/force-restart` - Request forced app restart
- `PUT /api/v1/apps/{app_id}/status/shutdown` - Request controlled app shutdown
- `PUT /api/v1/apps/{app_id}/status/force-shutdown` - Request forced app shutdown
- `GET /api/v1/components/{component_id}/status` - Read component lifecycle status
- `PUT /api/v1/components/{component_id}/status/start` - Request component start transition
- `PUT /api/v1/components/{component_id}/status/restart` - Request controlled component restart
- `PUT /api/v1/components/{component_id}/status/force-restart` - Request forced component restart
- `PUT /api/v1/components/{component_id}/status/shutdown` - Request controlled component shutdown
- `PUT /api/v1/components/{component_id}/status/force-shutdown` - Request forced component shutdown

`GET /status` always returns a response. For apps, the status is read from the ROS 2 lifecycle `GetState` service when the node is a managed lifecycle node (`active` -> `ready`; any other state, or an unreachable/timed-out read, -> `notReady`); plain (unmanaged) nodes fall back to graph presence (`is_online`). For components, the host component is `ready` while the gateway is reachable; any other local component is `notReady` when it hosts apps and all of them are offline, and `ready` otherwise (including when it hosts no apps). `PUT /status/{action}` returns `501 Not Implemented` until a substrate plugin registers a `LifecycleProvider` for the entity. Accepted transitions return `202` with a `Location` header pointing back to `GET /status`.

### Vendor Extension Endpoints

- `GET /api/v1/{entity}/{id}/x-medkit-topic-beacon` - Topic beacon metadata
- `GET /api/v1/{entity}/{id}/x-medkit-param-beacon` - Parameter beacon metadata
- `GET /api/v1/{entity}/{id}/x-medkit-procfs` - Process info (procfs plugin)
- `GET /api/v1/{entity}/{id}/x-medkit-systemd` - Systemd unit status
- `GET /api/v1/{entity}/{id}/x-medkit-container` - Container runtime info
- `GET /api/v1/functions/{function_id}/x-medkit-graph` - ROS 2 dataflow graph for a
  Function. Functions only: the graph provider mounts the route on
  `functions/([^/]+)/x-medkit-graph` and registers the capability for that entity type
  alone.

### API Reference

#### GET /api/v1/areas

Lists all discovered areas in the system.

**Example:**
```bash
curl http://localhost:8080/api/v1/areas
```

**Response:**
```json
{
  "items": [
    {
      "id": "powertrain",
      "name": "powertrain",
      "href": "/api/v1/areas/powertrain"
    },
    {
      "id": "chassis",
      "name": "chassis",
      "href": "/api/v1/areas/chassis"
    }
  ]
}
```

#### GET /api/v1/components

Lists all discovered components across all areas.

**Example:**
```bash
curl http://localhost:8080/api/v1/components
```

**Response:**
```json
{
  "items": [
    {
      "id": "my_hostname",
      "name": "my_hostname",
      "href": "/api/v1/components/my_hostname"
    }
  ]
}
```

**Response Fields:**
- `id` - Component identifier (hostname in runtime mode, or manifest-defined)
- `name` - Human-readable name
- `href` - URI to the component capabilities endpoint

#### GET /api/v1/areas/{area_id}/components

Lists all components within a specific area.

**Example (Success):**
```bash
curl http://localhost:8080/api/v1/areas/powertrain/components
```

**Response (200 OK):**
```json
{
  "items": [
    {
      "id": "temp_sensor",
      "name": "temp_sensor",
      "href": "/api/v1/components/temp_sensor"
    },
    {
      "id": "rpm_sensor",
      "name": "rpm_sensor",
      "href": "/api/v1/components/rpm_sensor"
    }
  ]
}
```

**Example (Error - Area Not Found):**
```bash
curl http://localhost:8080/api/v1/areas/nonexistent/components
```

**Response (404 Not Found):**
```json
{
  "error": "Area not found",
  "area_id": "nonexistent"
}
```

**URL Parameters:**
- `area_id` - Area identifier (e.g., `powertrain`, `chassis`, `body`)

**Use Cases:**
- Filter components by domain (only show powertrain components)
- Hierarchical navigation (select area → view its components)
- Area-specific health checks

### Item Ids and Their Providers

An entity that draws items from members - an Area, a Function, or a Component
with hosted apps - names the contributing members of every listed item in
`x-medkit.member_ids`.

Ids stay bare. An item id is the ROS name its member uses: the topic path for
`/data`, the service or action short name for `/operations`. That does not
change with aggregation, which is the ordinary case - in runtime discovery
every App hangs off the single host Component.

An id is qualified only when it is ambiguous, meaning more than one item in the
merged collection carries it:

```
<member_id>:<item_id>
```

Ambiguity is decided after the peer fan-out, since neither gateway can see the
collision alone. Two members exposing the operation short name `calibrate` at
different ROS paths are two items with one id, so both are qualified, and so
are a service on one member and an action on another at one ROS path: each is
described and run as its own kind under its qualified id. A topic
path names one topic however many members publish and subscribe to it, so it
stays bare and lists its contributors in `member_ids`; it is qualified only if
two gateways each contribute an item under that path.

An operation's short name is the last segment of its ROS path, so ONE member
can carry it twice - `left/calibrate` and `right/calibrate` are two operations
called `calibrate`. The member half names that member for both copies and
separates nothing, so those items take the ROS path, leading slash stripped, as
their item half:

```
robot/left/calibrate                       # on the App itself
primary_calibration:robot/left/calibrate   # on an entity that aggregates it
```

The form is decided per provider: a short name that its own provider carries
once keeps that short name, whatever any other provider does with it. `/data`
already addresses its items by path, so the split at the first colon is
unchanged - a ROS path carries no colon.

A member half a peer supplied is read through the collision rename before it is
used. A peer names its own leaves as its own tree names them, and an App whose
id collided with a local one is merged here under `<peer>__<id>` - so the name
the peer sends names the LOCAL leaf. Items that arrive through the peer fan-out
are re-attributed to the id the merge gave their owner, in `member_ids`, in a
configuration's `x-medkit.source` and in the member half of the id itself, so
every id the collection offers addresses the copy it names: a `PUT` to a peer's
configuration reaches the peer, not the local App that shares its member's id.
An item of a member the merge left out, or one the peer never declared, is not
listed. A relayed fault event names the entity it is attributed to by the id
served here too.

`x-medkit.available` on a listed item is a statement about its MEMBER: it
appears, as `false`, only when the gateway that owns the item is not answering.
An entity declared on this gateway alone can still host a member another gateway
runs; no peer contributes the entity, so its collection fan-out never runs, and
that says nothing about the member. Such an item is listed as usual and the
request for it is dispatched to the member's own route.

- A bare id that names one item works on every route, which is what the web UI,
  the Foxglove panel, the MCP tools and the generated OpenAPI document all send.
- `POST /{entity}/operations/{id}/executions` with a bare id several members
  provide is `400 invalid-request`, naming the qualified form and the members.
  A short name one member carries twice is `400` too, naming the ROS paths that
  collided. Either refusal carries `parameters.operation_ids`: the ids that do
  address what collided, as the collection lists them.
- A qualified id is accepted on single-item routes; an unknown member half, an
  item half that member does not provide, or a member half followed by nothing,
  is `404` - which is what tells an absent item apart from one that exists and
  carries no data.
- `GET /{entity}/operations/{id}` and `GET /{entity}/operations/{id}/executions`
  refuse exactly what the execution refuses, with the same body. An unambiguous
  bare id reads and lists unchanged.

`GET /{entity}/operations/{id}/executions` resolves the id by the same rule, so
a member-qualified id and a ROS-path id both work, and has three distinct
answers: an action returns its goals, a service returns `200` with an empty
`items` array (a service call completes inside its `POST` and leaves no
execution resource), and an id naming no operation is `404` unless goals
started under it are still tracked, as they are once its action server is
gone, or its node and with it the App runtime discovery made for it. Goals live
on the gateway that sent them, so an id naming a peer-owned member is
dispatched to that member's own route exactly as the `POST` was. The `POST`
itself reaches a peer member whose operation this gateway's cache does not hold
yet, as the listing offers it through the fan-out: a qualified id goes to the
member it names, unless the cache holds an operation of that name under that
member (its own, or one of an App the named Component hosts); a bare id goes to
the one member the peers list it under, read from them only on that miss (not
with `X-Medkit-No-Fan-Out`), is `400` when two members list it, also at one ROS
path on two gateways, and is `504 not-responding` naming the peers in
`parameters.failed_peers` when a contributing peer did not answer that read. A
bare id the cache resolves starts the cached operation. The member answers, and
`404`s an operation it lacks. A grouping records the member it forwarded a
goal's start to, with its peer and its id there, and the status, stop and cancel
of the goal follow that record before the cache: by the bare id they still reach
the goal once the cache drops the operation, while a second member carries the
id, or after the id moved to another member, and by either id once the member
itself left the cache, also through a Component that lost its last App. The list
by the bare id goes to that member when the cache no longer lists the operation
and every goal the grouping started under the id went to it; while two members
carry the bare id it is `400`, and each member's goals are listed under its
qualified id. The status, stop and
cancel of an execution on an entity a peer owns whole - a peer's own App, a
Component it contributes as a leaf - are forwarded to that peer as the `POST`
was, whatever operations this gateway's cache lists for the entity: a plugin
operation with no ROS path, or one added since the last refresh, is followed
up like any other. Only on a grouping entity does the cached list pick the
member. The `Location` a forwarded `201` or `202` comes back with names the
entity by the id it is served under here, as a path on this gateway - for an
App renamed on collision, `<peer>__<id>`, not the peer's own id, which names
the local namesake. So do the fields of a forwarded answer that name an entity
(`x-medkit.entity_id`, a trigger's `event_source`, an error's
`parameters.entity_id`; the list is in `design/aggregation.rst`), and the
`resource` a trigger or a cyclic subscription is created with reaches the peer
in the peer's own id.

A member-qualified request is served by the gateway that owns that member, on
the member's own entity route. An aggregating entity holds nothing itself and
its members can belong to different gateways, so

```
POST /api/v1/functions/vehicle_health/operations/peer_calibration:calibrate/executions
```

becomes, when `peer_calibration` belongs to a peer,

```
POST /api/v1/apps/peer_calibration/operations/calibrate/executions
```

on that peer, and the peer's answer is what the client gets. The ROS service or
topic behind the id lives on the owner's graph and nowhere else. A locally owned
member is served here as before. This covers `GET` and `PUT` of one `/data` item,
`POST` of an `/operations` execution, and `GET`, `PUT` and `DELETE` of one
`/configurations` item.

An id needs no member half to reach its owner. A `/data` item one member provides
keeps its bare id - qualification follows ambiguity, not aggregation - so the bare
topic path is the id the collection hands back, and it is dispatched by the member
the tree records as providing that topic:

```
GET /api/v1/functions/vehicle_health/data/chassis%2Fbrakes%2Fpressure
```

becomes, when every member providing `/chassis/brakes/pressure` belongs to one
peer,

```
GET /api/v1/apps/pressure_sensor/data/chassis/brakes/pressure
```

A topic a member this gateway runs provides is sampled here, unchanged; a topic
whose providers are spread across gateways names no single place, and the local
graph answers it as before. `/operations` resolves a bare id the same way: the
operation is resolved first, and the member owning its ROS path is where the
execution is sent.

`/configurations` keeps its own id scheme, `<app_id>:<param_name>`, whose member
half is the app id. Nothing on the owning gateway is aggregating, so the
parameter is addressed there by its bare name:

```
PUT /api/v1/functions/vehicle_health/configurations/peer_calibration:calibration_offset
```

becomes

```
PUT /api/v1/apps/peer_calibration/configurations/calibration_offset
```

and the write lands on the ROS node that declares the parameter. Peer
parameters reach the `GET /{entity}/configurations` listing through the
collection fan-out, and the ids it offers are the ids the single-item routes
accept. A peer whose side of the entity has one node lists its parameters bare
(`calibration_offset`, or `ns:gain` - a ROS 2 parameter name may hold colons),
and a bare id is served by the local nodes, so the listing qualifies such an
item with the App the peer names as its owner in the `x-medkit.parameters` of
its answer, by the id served here (`peer_calibration:calibration_offset`). The
peer's Apps that run no node do not change that. An answer with no
`x-medkit.parameters` is qualified with the one App that peer contributes to the
entity; an item placed neither way is left out and named in
`x-medkit.peer_dropped_items`.

The member half is recognised when the text before the first colon names a
member of the addressed entity. How many ROS nodes this gateway resolves for the
entity does not enter into it: a member another gateway runs reports no ROS
binding here, so an entity whose members are all peer-owned resolves none and an
entity running one node of its own can still have peer-owned members beside it.
Both take the same id form as an entity with several local nodes, and neither
changes the ids the listing offers. A prefix naming no member is part of the
parameter name.

`DELETE /{entity}/configurations` resets the nodes this gateway runs, so a
member another gateway runs is not reset by it. That is reported rather than
implied: `207` instead of `204`, with the member named and the gateway that owns
it named with it.

Reachability is settled first, so a
member whose gateway has gone silent answers `504 not-responding` instead of a
`502` from a connection that could not be made. `X-Medkit-No-Fan-Out` bounds the
collection fan-out and does not change where a member-qualified request is
served - it already names its owner and is one hop.

Ambiguity is decided from the declared tree, which includes a peer's declared
operations held locally. The answer therefore does not change with who is
reachable, costs no network call, and cannot be altered by a client-supplied
header.

A refresh describes a peer or it does not. Reading one takes several requests -
the four entity lists, the nested `subareas` and `subcomponents` collections,
the per-entity detail that carries a Component's relationships and a Function's
hosts, and each app's `operations` - and if any of them cannot be read, the
whole refresh is dropped instead of published with the missing branch silently
absent. So is a refresh that would keep more of a peer than its bounds allow:
more than 1000 operations or data items for one App, more than 1000
dependencies for one Component or Function, or more than 250,000 records or
16 MiB of text in all (see the aggregation configuration docs). The peer's last
complete declaration stands for another cycle. Two statuses
carry a meaning of their own and are read instead: a `404` on a nested
collection route means the peer runs a gateway that predates that route, so
those members are omitted, the rest of the peer merges normally and the absent
routes are logged once per refresh; a `504 not-responding` on any route hanging
off an entity - its detail, or one of its nested collections - is the peer
saying it holds that id and whoever contributes it has gone quiet, which is what
an aggregating peer answers for a declaration it is retaining, so the entity is
kept as its list named it and marked `x-medkit.available: false`. A nested
collection answering that way costs only the members that route carries; read as
a failed request it would discard the whole peer, so one unreachable member
anywhere behind it would freeze this gateway's view of that peer. A `504`
without `not-responding` says nothing about an entity and still drops the
refresh.

`x-medkit.available` is read back off a peer's response with a default of
`true`, since it is emitted only when false. Beyond one hop that is the only
thing carrying the fact: an App also has `is_online`, a Component has nothing
else, so without it the head of a three-gateway chain reports a leaf behind a
dead gateway as reachable.

When a peer stops answering, the entities it declared in its manifest are
retained and marked unavailable (`x-medkit.available: false`,
`x-medkit.is_online: false`); the ones it only discovered at runtime disappear.
`available: false` answers "can a request get there", so it is earned by a
failed health check alone - a peer that still answers `/health` keeps its
entities as they were last read even when a refresh against it came back
incomplete.
A retained member keeps the operations it last reported: they stay listed on the
aggregating entity marked `x-medkit.available: false`, and still count towards
ambiguity, so a qualified id never degrades back to a bare one that execution
would refuse. A request addressed to a retained entity answers
`504 not-responding` naming the member, instead of being forwarded to the silent
peer as a `502`. `/health`
still reports the peer itself as `offline` - entity availability and peer
health are separate questions.

`/configurations` predates this rule and keeps its own: on a multi-node entity
every parameter id is `<app_id>:<param_name>`, a bare id is refused on write,
and items carry `x-medkit.source` rather than `member_ids`. The node count
decides which ids the listing offers; which ids it accepts is decided by the
member set, so the qualified form works on an entity whose members are all
peer-owned too.

### Component Data Read Endpoints

#### GET /api/v1/components/{component_id}/data

Read all topic data from a specific component.

**Example:**
```bash
curl http://localhost:8080/api/v1/components/temp_sensor/data
```

**Response (200 OK):**
```json
{
  "items": [
    {
      "topic": "/powertrain/engine/temperature",
      "timestamp": 1732377600000000000,
      "data": {
        "temperature": 85.5,
        "variance": 0.0
      }
    }
  ]
}
```

**Example (Error - Component Not Found):**
```bash
curl http://localhost:8080/api/v1/components/nonexistent/data
```

**Response (404 Not Found):**
```json
{
  "error": "Component not found",
  "component_id": "nonexistent"
}
```

**URL Parameters:**
- `component_id` - Component identifier (e.g., `temp_sensor`, `rpm_sensor`)

**Response Fields:**
- `topic` - Full topic path
- `timestamp` - Unix timestamp (nanoseconds since epoch) when data was sampled
- `data` - Topic message data as JSON object

**Behavior:**
- Returns array of all topics under the component's namespace
- Each topic is sampled once using native rclcpp GenericSubscription
- Empty array `[]` returned if component has no topics
- Configurable timeout per topic (default: 2 seconds)

**Use Cases:**
- Remote diagnostics - Read all sensor values from a component
- System monitoring - Get current state of all component topics
- Data logging - Periodic sampling of component data

**Performance Considerations:**
- Topic sampling uses **parallel execution** with configurable concurrency
- Default: up to 8 topics sampled in parallel (configurable via `data_provider.max_parallel_samples`)
- Response time scales with batch count: `ceil(topics / batch_size) × timeout`
- 3-second timeout per topic to accommodate slow-publishing topics

#### GET /api/v1/components/{component_id}/data/{topic_name}

Read data from a specific topic within a component.

**Example:**
```bash
curl http://localhost:8080/api/v1/components/temp_sensor/data/temperature
```

**Response (200 OK):**
```json
{
  "topic": "/powertrain/engine/temperature",
  "timestamp": 1732377600000000000,
  "data": {
    "temperature": 85.5,
    "variance": 0.0
  }
}
```

**Example (Error - Topic Not Found):**
```bash
curl http://localhost:8080/api/v1/components/temp_sensor/data/nonexistent
```

**Response (404 Not Found):**
```json
{
  "error": "Topic not found or not publishing",
  "component_id": "temp_sensor",
  "topic_name": "nonexistent"
}
```

**Example (Error - Component Not Found):**
```bash
curl http://localhost:8080/api/v1/components/nonexistent/data/temperature
```

**Response (404 Not Found):**
```json
{
  "error": "Component not found",
  "component_id": "nonexistent"
}
```

**Example (Error - Invalid Topic Name):**
```bash
curl http://localhost:8080/api/v1/components/temp_sensor/data/invalid-name
```

**Response (400 Bad Request):**
```json
{
  "error": "Invalid topic name",
  "details": "Entity ID contains invalid character: '-'. Only alphanumeric and underscore are allowed",
  "topic_name": "invalid-name"
}
```

**URL Parameters:**
- `component_id` - Component identifier (e.g., `temp_sensor`, `rpm_sensor`)
- `topic_name` - Topic name within the component (e.g., `temperature`, `rpm`)

**Response Fields:**
- `topic` - Full topic path (e.g., `/powertrain/engine/temperature`)
- `timestamp` - Unix timestamp (nanoseconds since epoch) when data was sampled
- `data` - Topic message data as JSON object

**Validation:**
- Both `component_id` and `topic_name` follow ROS 2 naming conventions
- Allowed characters: alphanumeric (a-z, A-Z, 0-9), underscore (_)
- Hyphens, special characters, and escape sequences are rejected

**Use Cases:**
- Read specific sensor value (e.g., just temperature, not all engine data)
- Lower latency than reading all component data
- Targeted monitoring of specific metrics

### Operations Endpoints

#### GET /api/v1/components/{component_id}/operations

List all operations (services and actions) available for a component.

**Example:**
```bash
curl http://localhost:8080/api/v1/components/calibration/operations
```

**Response (200 OK):**
```json
{
  "items": [
    {
      "name": "calibrate",
      "path": "/powertrain/engine/calibrate",
      "type": "std_srvs/srv/Trigger",
      "kind": "service",
      "type_info": {
        "schema": "...",
        "default_value": "..."
      }
    }
  ]
}
```

#### POST /api/v1/components/{component_id}/operations/{operation_id}/executions

Execute an operation (call a service or send an action goal).

**Example (Service Call):**
```bash
curl -X POST http://localhost:8080/api/v1/components/calibration/operations/calibrate/executions \
  -H "Content-Type: application/json" \
  -d '{"parameters": {}}'
```

**Response (200 OK - Service):**
```json
{
  "parameters": {
    "success": true,
    "message": "Calibration triggered"
  }
}
```

**Example (Action Goal):**
```bash
curl -X POST http://localhost:8080/api/v1/components/long_calibration/operations/long_calibration/executions \
  -H "Content-Type: application/json" \
  -d '{"parameters": {"order": 10}}'
```

**Response (202 Accepted - Action):**
```json
{
  "id": "abc123def456...",
  "status": "running"
}
```

**Headers:** `Location: /api/v1/components/long_calibration/operations/long_calibration/executions/abc123def456...`

#### GET /api/v1/components/{component_id}/operations/{operation_id}/executions/{execution_id}

Get the status of an action execution.

**Example:**
```bash
curl http://localhost:8080/api/v1/components/long_calibration/operations/long_calibration/executions/abc123def456
```

**Response (200 OK):**
```json
{
  "status": "running",
  "capability": "execute",
  "parameters": {
    "sequence": [0, 1, 1, 2, 3]
  },
  "x-medkit": {
    "goal_id": "abc123def456...",
    "ros2_status": "executing",
    "ros2": {
      "action": "/powertrain/engine/long_calibration",
      "type": "example_interfaces/action/Fibonacci"
    }
  }
}
```

**Status Values:** `running`, `completed`, `failed`

#### DELETE /api/v1/components/{component_id}/operations/{operation_id}/executions/{execution_id}

Cancel a running action execution.

**Example:**
```bash
curl -X DELETE http://localhost:8080/api/v1/components/long_calibration/operations/long_calibration/executions/abc123def456
```

**Response:** `204 No Content` (empty body) - the cancellation is underway. Also
returned when the cancel response was lost but the action's status stream
already shows the goal cancelling.

**Other outcomes:**

| Status | Meaning |
|--------|---------|
| `400` | The action server answered and refused (`x-medkit-ros2-action-rejected`, `return_code` 1-3) |
| `404` | No such execution (`resource-not-found`) - including one evicted while the request was in flight |
| `500` | The cancel could not be delivered or parsed (`x-medkit-ros2-action-unavailable`) |
| `503` | The cancel service is gone - the action server died (`x-medkit-ros2-action-unavailable`) |
| `504` | No answer within the cancel budget and the status stream does not show the goal cancelling, so the outcome is unknown (`not-responding`) |

The cancel budget is `service_call_timeout_sec` (default 10 s) plus up to 2 s of
cancel-service discovery. On `504`, poll the execution resource above and read
`x-medkit.ros2_status` - the SOVD `status` field renders both `CANCELED` and
`ABORTED` as `failed`, so it cannot tell you whether the cancellation took
effect.

#### PUT /api/v1/components/{component_id}/operations/{operation_id}/executions/{execution_id}

Send a control command to a running execution. ROS 2 actions implement the SOVD
`stop` capability, which maps to action cancel and shares the outcome table
above (with `202 Accepted` in place of `204`, plus `409` when `execute` is
requested on an execution that is still running).

```bash
curl -X PUT -H 'Content-Type: application/json' -d '{"capability": "stop"}' \
  http://localhost:8080/api/v1/components/long_calibration/operations/long_calibration/executions/abc123def456
```

### Role Lists

`auth.roles.<viewer|operator|configurator>.<GET|POST|PUT|DELETE>` narrow what a
built-in role may call, across all entities, for example
`auth.roles.viewer.GET: ["/faults"]`. A list only removes access. It needs
`auth.enabled: true` and `auth.require_auth_for: "all"`. A refused request is
HTTP 403 with the OAuth2 `insufficient_scope` body. The gateway exits at start
with one `FATAL` line when a list is wrong. With `auth.hide_inaccessible: true`
a role is also shown only what its `GET` lists grant and the way to it: entity
lists, relation lists, `capabilities`, member fields and the data, operation,
configuration and fault lists (with their `x-medkit` member fields and counts) are
filtered, a configuration list does not query a member that no entry names, and the
`/docs` documents describe only the paths and operations the role may use. See the
authentication tutorial and the role lists design page.

### Authentication Endpoints

#### POST /api/v1/auth/authorize

Authenticate using OAuth2 client credentials flow. Returns access and refresh tokens.

All three `/auth/*` endpoints authenticate the client (RFC 6749 section 2.3.1): HTTP Basic (`curl -u id:secret`; RFC 6749 form-urlencodes the id and the secret before base64, and `curl -u` does not, so a `+` or `%` in a secret is sent as `%2B` or `%25`; `openssl rand -hex 32` makes secrets without either) or `client_id` and `client_secret` in the body, never both. Over plain HTTP the secret travels in clear text; use HTTPS (`gateway_https.launch.py`) or a TLS proxy when clients authenticate over a network. They accept JSON or form-urlencoded bodies. Every answer their handlers write carries `Cache-Control: no-store` and `Pragma: no-cache`; the rate limiter's 429 and the 413 the HTTP server can answer for an over-large body come before the handler and carry neither.

Changes for existing clients: refresh and revoke need the client's credentials; `/auth/authorize` without credentials answers 401; an invalid refresh token answers 400, not 401; revoking an access token answers 400; a missing `grant_type` answers `invalid_request`.

**Example (JSON):**
```bash
curl -X POST http://localhost:8080/api/v1/auth/authorize \
  -H "Content-Type: application/json" \
  -d '{
    "grant_type": "client_credentials",
    "client_id": "my_client",
    "client_secret": "my_secret"
  }'
```

**Example (Form URL-encoded, HTTP Basic):**
```bash
curl -X POST http://localhost:8080/api/v1/auth/authorize \
  -u my_client:my_secret \
  -d grant_type=client_credentials
```

**Response (200 OK):**
```json
{
  "access_token": "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9...",
  "token_type": "Bearer",
  "expires_in": 3600,
  "refresh_token": "dGhpcyBpcyBhIHJlZnJlc2ggdG9rZW4...",
  "scope": "admin"
}
```

**Response (401 Unauthorized - Invalid Credentials):**
```json
{
  "error": "invalid_client",
  "error_description": "Invalid client credentials"
}
```

#### POST /api/v1/auth/token

Refresh an access token using a refresh token. The client authenticates, and the refresh token must have been issued to it.

**Example:**
```bash
curl -X POST http://localhost:8080/api/v1/auth/token \
  -u my_client:my_secret \
  -d grant_type=refresh_token \
  -d refresh_token=dGhpcyBpcyBhIHJlZnJlc2ggdG9rZW4...
```

**Response (200 OK):**
```json
{
  "access_token": "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9...",
  "token_type": "Bearer",
  "expires_in": 3600,
  "refresh_token": "dGhpcyBpcyBhIHJlZnJlc2ggdG9rZW4...",
  "scope": "admin"
}
```

**Note:** The `refresh_token` in the response is the same token that was sent in the request (not a new token). Refresh token rotation is not implemented.

A refresh token that is unknown, expired, revoked or issued to another client answers `400 invalid_grant`; missing or wrong client credentials answer `401 invalid_client`.

#### POST /api/v1/auth/revoke

Revoke a refresh token of the authenticated client, and the access tokens minted from it (RFC 7009).

**Example:**
```bash
curl -X POST http://localhost:8080/api/v1/auth/revoke \
  -u my_client:my_secret \
  -d token=dGhpcyBpcyBhIHJlZnJlc2ggdG9rZW4... \
  -d token_type_hint=refresh_token
```

A token that does not verify answers 200 and changes nothing. An access token answers `400 unsupported_token_type`; another client's refresh token answers `400 invalid_grant`.

**Response (200 OK):**
```json
{
  "status": "revoked"
}
```

### Configurations Endpoints

#### GET /api/v1/components/{component_id}/configurations

List all parameters for a component.

**Example:**
```bash
curl http://localhost:8080/api/v1/components/temp_sensor/configurations
```

**Response (200 OK):**
```json
{
  "component_id": "temp_sensor",
  "node_name": "/powertrain/engine/temp_sensor",
  "parameters": [
    {
      "name": "publish_rate",
      "value": 2.0,
      "type": "double"
    },
    {
      "name": "min_temp",
      "value": -40.0,
      "type": "double"
    }
  ]
}
```

#### GET /api/v1/components/{component_id}/configurations/{param}

Get a specific parameter value.

**Example:**
```bash
curl http://localhost:8080/api/v1/components/temp_sensor/configurations/publish_rate
```

**Response (200 OK):**
```json
{
  "component_id": "temp_sensor",
  "parameter": {
    "name": "publish_rate",
    "value": 2.0,
    "type": "double"
  }
}
```

#### PUT /api/v1/components/{component_id}/configurations/{param}

Set a parameter value.

**Example:**
```bash
curl -X PUT http://localhost:8080/api/v1/components/temp_sensor/configurations/publish_rate \
  -H "Content-Type: application/json" \
  -d '{"value": 5.0}'
```

**Response (200 OK):**
```json
{
  "status": "success",
  "component_id": "temp_sensor",
  "parameter": {
    "name": "publish_rate",
    "value": 5.0,
    "type": "double"
  }
}
```

#### DELETE /api/v1/components/{component_id}/configurations/{param}

Reset a parameter to its default (initial) value.

**Example:**
```bash
curl -X DELETE http://localhost:8080/api/v1/components/temp_sensor/configurations/min_temp
```

**Response (200 OK):**
```json
{
  "name": "min_temp",
  "value": -40.0,
  "type": "double",
  "reset_to_default": true
}
```

#### DELETE /api/v1/components/{component_id}/configurations

Reset all parameters to their default (initial) values.

**Example:**
```bash
curl -X DELETE http://localhost:8080/api/v1/components/temp_sensor/configurations
```

**Response (200 OK):**
```json
{
  "node_name": "/powertrain/engine/temp_sensor",
  "reset_count": 5,
  "failed_count": 0
}
```

**Response (207 Multi-Status - Partial Success):**
```json
{
  "node_name": "/powertrain/engine/temp_sensor",
  "reset_count": 3,
  "failed_count": 2,
  "failed_parameters": ["read_only_param1", "read_only_param2"]
}
```

### Faults Endpoints

Faults represent errors or warnings reported by system components. The gateway provides access to fault records stored in `ros2_medkit_fault_manager`.

One record is the pair (`fault_code`, owner). For a code the fault manager keeps `per_source` (see `fault_thresholds.yaml`), the owner is the `source_id` the reporter used and the one entry of `reporting_sources`, so two sources reporting one such `fault_code` are two records, each with its own status, occurrence count and timestamps, and each cleared on its own. Any other code has one shared record that every source reports into. A record is in an entity's scope when one of its reporting sources is, so a shared record two apps reported is on both apps' pages and every entity above them, and a `DELETE` of it through any of them clears the one record for both, unless another client locks the faults of an entity holding it: then the per-code `DELETE` answers that entity's `409` and the bulk `DELETE` skips the record.

An entity shows each `fault_code` once. The entry of a code covers every record of it in the entity's scope: on an app, the record of its own source and of its sub-sources (`<source>/<suffix>`); on a component, an area or a function, every record of the code under it. An entry of several records is their merge: the most advanced status (`CONFIRMED` > `PREFAILED` > `PREPASSED` > `HEALED` > `CLEARED`), the highest severity, the summed occurrence count, the earliest first and the latest last occurrence, the union of reporting sources, and the description and environment data of the `CONFIRMED` record that occurred last (else of the record that occurred last). `x-medkit.records` names each record of an entry: `app_id` and `source_id` for a `per_source` record, `reporting_sources` for a shared one, and its `status`. A fault item carries vendor fields only inside `x-medkit`, so it has no top-level `source_id`. The detail of one `per_source` record also names its owner as `x-medkit.owner`; a shared record names no owner anywhere. `GET /api/v1/faults` is not an entity and lists one item per record.

`GET` and `DELETE` on `/api/v1/{entity-path}/faults/{fault_code}` act on every record of the code in the entity's scope, whatever its status and muted or not; the `DELETE` clears each with its own owner. `DELETE /api/v1/{entity-path}/faults` clears each record the entity's fault list shows. Like that list, it leaves muted records alone. When the fault manager refuses to clear a record, the bulk route, and the per-code route for a code that covers several records, answer `500` with `parameters.failed_codes`.

A recording belongs to the fault records it is attached to, each a (`fault_code`, owner) pair. `GET /api/v1/{entity-path}/bulk-data/rosbags/{recording_id}` serves it when one of those records is in the entity's fault scope, the scope its fault list uses, so every recording an entity lists downloads through it, on the manifest and file routes too. A fault code in place of the recording id serves the newest recording among the entity's records of that code. Owning a record of the same code is not enough: two apps reporting one `per_source` code each download only their own recording, cleared or not, and the component hosting both serves both. When the fault manager does not answer a call that decides this, the download answers `503`, not `404`.

A fault list's `x-medkit.source_id` is not an owner: it is the addressed entity's own namespace path.

- `GET /api/v1/faults` - List all faults across the system (convenience API for dashboards)
- `GET /api/v1/faults/stream` - Real-time fault event stream via Server-Sent Events (SSE)
- `GET /api/v1/components/{component_id}/faults` - List faults for a specific component
- `GET /api/v1/components/{component_id}/faults/{fault_code}` - Get a specific fault
- `DELETE /api/v1/components/{component_id}/faults/{fault_code}` - Clear a fault

Snapshots are not a separate endpoint. A fault response carries them inline in
`environment_data.snapshots[]`, and a rosbag recording is downloaded through the
bulk-data endpoints (`GET /api/v1/{entity-path}/bulk-data/rosbags/{id}`).

#### GET /api/v1/faults

List all faults across the system. This is a convenience API for dashboards and monitoring tools that need a complete system health view without iterating over individual components.

**Query Parameters:**
- `status` - Filter by fault status: `pending`, `confirmed`, `cleared`, `all` (default: `pending` + `confirmed`)

**Example:**
```bash
curl http://localhost:8080/api/v1/faults
curl http://localhost:8080/api/v1/faults?status=all
```

**Response (200 OK):**
```json
{
  "items": [
    {
      "fault_code": "NAVIGATION_PATH_BLOCKED",
      "severity": 2,
      "severity_label": "ERROR",
      "description": "Navigation failed - cannot find valid path to goal",
      "reporting_sources": ["/nav2_fault_reporter"],
      "status": "PREFAILED",
      "first_occurred": 1735830000,
      "last_occurred": 1735830000,
      "occurrence_count": 1
    }
  ],
  "x-medkit": {"count": 1, "muted_count": 0, "cluster_count": 0}
}
```

**Response (400 Bad Request - Invalid Status):**
```json
{
  "error": "Invalid status parameter",
  "details": "Valid values: pending, confirmed, cleared, all",
  "parameter": "status",
  "value": "invalid"
}
```

#### GET /api/v1/faults/stream

Real-time fault event stream using Server-Sent Events (SSE). Clients receive instant notifications when faults are confirmed, updated, or cleared.

**Features:**
- **Real-time notifications**: Events pushed instantly when fault state changes
- **Automatic reconnection**: Supports `Last-Event-ID` header for seamless reconnection
- **Keepalive**: Sends `:keepalive` comment every 30 seconds to prevent timeouts
- **Event buffer**: Buffers up to 100 recent events for reconnecting clients. Under overflow the buffer evicts entries every live client has already received, then `fault_updated` entries superseded by a newer event for the same fault record (the same code and owner) - a lagging client still converges on the current state of every fault and loses no status transition. Anything beyond that (a superseded transition, or an event with no newer sibling) is genuinely lost for lagging clients: those losses are counted and logged as drops, and an affected client should refetch `GET /api/v1/faults` to resynchronize
- **Entity context (SOVD payload extension)**: When an entity's fault scope holds the record's first reporting source, the payload carries an `x-medkit` object with `entity_type` and `entity_id` fields naming that entity, so consumers can hit `/{entity_type}/{entity_id}/bulk-data/rosbags/{fault_code}` directly without enumerating entities. That address serves the fault's newest recording; to reach an older one, list `/bulk-data/rosbags` and use the descriptor `id` (the recording id). When the named entity holds several records of the code (for example two owners below one app's node), the address serves the newest recording among them
- **Correlation payload**: when a root-cause event auto-clears correlated symptom faults, the payload carries their codes in `auto_cleared_codes` (omitted when empty); those symptoms get no event of their own

**Event Types:**
- `fault_confirmed` - Fault transitioned to CONFIRMED status
- `fault_updated` - Fault data changed without a status transition (`last_occurred`, severity, reporting sources). Not `occurrence_count`, which only changes on an occurrence edge
- `fault_cleared` - Fault ended: cleared via ClearFault service, or auto-healed by PASSED events (check `fault.status` for `CLEARED` vs `HEALED`)
- `stream_reset` - Events were lost: the stream could not resume from the client's `Last-Event-ID`, or the client fell behind the buffer while connected; re-read `GET /api/v1/faults` (see Reconnection below)

**Example:**
```bash
curl -N http://localhost:8080/api/v1/faults/stream
```

**Response (SSE Stream):**
```
:keepalive

id: 1765432100000001
event: fault_confirmed
data: {"event_type":"fault_confirmed","fault":{"fault_code":"MOTOR_OVERHEAT",...},"timestamp":1735830000.123,"x-medkit":{"entity_type":"apps","entity_id":"motor_controller"}}

id: 1765432100000002
event: fault_cleared
data: {"event_type":"fault_cleared","fault":{"fault_code":"MOTOR_OVERHEAT",...},"timestamp":1735830060.456,"x-medkit":{"entity_type":"apps","entity_id":"motor_controller"}}
```

**SOVD payload extension `x-medkit.entity_*`** (non-standard, SOVD-compatible): Resolution uses the per-entity fault scope rule, the same in every discovery mode and for every event type including `fault_cleared`. The named entity is the app that owns the record's owner, either as its node FQN (the bare id for an external app) or as a path child of it (`<fqn>/...`), or else the external component whose id is the owner or a path parent of it. When nested node paths give several such apps, the one with the longest owned source is named, and a tie goes to the smallest id. The last path segment of the owner is never read as an app id. Resolution is snapshotted at event arrival, so an event replayed from the buffer after discovery removed that entity still names it. When no entity owns the record, the entire `x-medkit` object is omitted and the consumer must fall back to discovery.

**Response (503 Service Unavailable - Client Limit Reached):**
```json
{
  "error": "Maximum number of SSE clients reached. Please try again later."
}
```

**Reconnection with Last-Event-ID:**
```bash
curl -N -H "Last-Event-ID: 3801776051205" http://localhost:8080/api/v1/faults/stream
```

This replays any buffered events with an id above 3801776051205, then continues streaming new events. Replayed `id` sequences may contain holes (e.g. 3801776051241, 3801776051243, 3801776051244) where buffer eviction removed superseded events; ids increase within a run but are never guaranteed contiguous. Each run starts numbering at a random id in [1, 2^52] (below 2^53, so JavaScript reads ids exactly), so a run does not know an id from an earlier one. When the stream cannot resume from `Last-Event-ID` - the id was not issued by this run (the gateway restarted, or the id is bogus) or the events after it were evicted from the buffer - the first frame is a `stream_reset` event with an empty `fault` and a `reason` of `id_unknown` or `events_evicted`. Events the client never received are gone, so its view of the faults is out of date: re-read `GET /api/v1/faults`. The frames after the reset replay what is still buffered after the newest lost event (for example the faults that confirmed after a restart), and the reset's `id` is a cursor the gateway can resume from. Without a `Last-Event-ID` header the whole buffer is replayed, after an id-only block (`id: <n>` and a blank line; it fires no event in an `EventSource`) whose `n` is the id just before the first replayed frame, or the newest id when the buffer is empty. A client that then gets only keepalives still has a cursor, so its reconnect after a gateway restart gets the `stream_reset` rather than a silent empty replay. A connected client that reads too slowly for the 100-event buffer gets a `stream_reset` mid-stream, with the `reason` `events_evicted` and the number of events it lost in `dropped`; the events still buffered for it follow. After the replay, an `id` gap that no `stream_reset` announced only skips updates that a newer event of the same fault replaced. On an aggregating gateway a peer's own `stream_reset` (that peer restarted) is relayed with `x-medkit.peer`; it can arrive mid-stream or in a later replay, and means that peer's events were lost: re-read `GET /api/v1/faults`.

Breaking changes: event ids are no longer 1, 2, 3 from each start: each run starts at a random id in [1, 2^52], so an id is not comparable with one from an earlier run; a `Last-Event-ID` above the newest id issued, which the stream used to treat as caught up, now gets `stream_reset`; `stream_reset` is a new event type whose `fault` is empty; and a stream opened without `Last-Event-ID` starts with an id-only block (`id: <n>` and a blank line), which fires no event in an `EventSource`.

#### GET /api/v1/components/{component_id}/faults

List one entry per fault code the component owns, through the apps it hosts plus, for an external component, its own id.

**Query Parameters:**
- `status` - Filter by fault status: `pending`, `confirmed`, `cleared`, `all` (default: `pending` + `confirmed`)

**Example:**
```bash
curl http://localhost:8080/api/v1/components/nav2_controller/faults
```

**Response (200 OK):**
```text
{
  "items": [...],
  "x-medkit": {"entity_id": "nav2_controller", "aggregation_level": "component", "aggregated": true, "count": 1}
}
```

#### Snapshots

Snapshots captured when a fault transitioned to CONFIRMED are returned inline
with the fault itself, in `environment_data.snapshots[]` of
`GET /api/v1/{entity-path}/faults/{fault_code}`. There is no separate snapshot
endpoint.

**Snapshot Configuration:**

Snapshots are configured via FaultManager parameters:

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `snapshots.enabled` | bool | `true` | Enable/disable snapshot capture |
| `snapshots.background_capture` | bool | `false` | Use background subscriptions (caches latest message) vs on-demand capture |
| `snapshots.timeout_sec` | double | `1.0` | Timeout waiting for topic message (on-demand mode) |
| `snapshots.max_message_size` | int | `65536` | Maximum message size in bytes (larger messages skipped) |
| `snapshots.default_topics` | string[] | `[]` | Topics to capture for all faults |
| `snapshots.config_file` | string | `""` | Path to YAML config file for `fault_specific` and `patterns` |
| `snapshots.recapture_cooldown_sec` | double | `60.0` | Min seconds between captures for the same fault record. |
| `snapshots.max_per_fault` | int | `10` | Max snapshots retained per fault record. |
| `snapshots.capture_pool_size` | int | `2` | Max concurrent capture threads under a fault storm (>= 1). Parallelizes snapshot capture only; rosbag stays single-writer (one fault at a time). |
| `snapshots.capture_queue_depth` | int | `16` | Max pending captures before the full-queue policy applies (>= 1). |
| `snapshots.capture_queue_full_policy` | string | `reject_newest` | Policy when the queue is full: `reject_newest` or `drop_oldest`. |

**Topic Resolution Priority:**
1. `fault_specific` - Exact match for fault code (configured via YAML config file)
2. `patterns` - Regex pattern match (configured via YAML config file)
3. `default_topics` - Fallback for all faults

**Example YAML config file** (`snapshots.yaml`):
```yaml
fault_specific:
  MOTOR_OVERHEAT:
    - /joint_states
    - /motor/temperature
patterns:
  "MOTOR_.*":
    - /joint_states
    - /cmd_vel
default_topics:
  - /diagnostics
```

#### Rosbag Recordings

Rosbag capture provides "black box" style recording - a ring buffer continuously
records configured topics, and when a fault is confirmed the buffer is flushed to
a bag file. This captures system state both **before and after** fault
confirmation.

A recording is listed and downloaded through the bulk-data endpoints:
`GET /api/v1/{entity-path}/bulk-data/rosbags` for the descriptors and
`GET /api/v1/{entity-path}/bulk-data/rosbags/{recording_id}` for the bytes. The
download serves one storage file, verbatim, named `<recording_id>.<format>`
(`.mcap` or `.sqlite3`). It is not an archive and it does not include the bag's
`metadata.yaml`.

Each descriptor carries `x-medkit.priority`, the recording's retention priority:
the highest priority of every fault attached to it, from each fault's current
severity, and `0` without a valid retention configuration. A client sorts by
`priority`, then by `creation_date`. The fault manager's own App, and an entity
that hosts it, lists every recording. A recording downloads under an entity whose
sources include the fault manager's node, or when one of its faults has a
reporting source equal to one of the entity's sources (the list's rule) or has
every reporting source at or below the entity's sources at a `/` boundary (the
rule of the entity's fault route, which advertises the URL).

`DELETE /api/v1/{entity-path}/bulk-data/rosbags/{recording_id}` deletes a
recording: every storage file of it, its directory, and every row that links a
fault to it, also faults of other entities. It answers `204` when every linked
fault is CLEARED or HEALED, and `409` (`precondition-not-fulfilled`, the active
codes in `parameters.fault_codes`) while one is PREFAILED, PREPASSED or
CONFIRMED; nothing is deleted then. `404` when the id is not a recording or the
entity may not download it, `503` when the fault manager, its store or its
audit log cannot answer. A `204` means the rows are gone; the fault manager
removes the directory right after, on its retention worker. The route needs the
OPERATOR role and answers `409` (`lock-broken`) while another client holds the
entity's `bulk-data` lock. `x-medkit.deletable` on each
descriptor says whether every linked fault is CLEARED or HEALED at the time of
the listing. The delete does not depend on the retention configuration.

For a recording held in a single storage file, which is the normal case, the
descriptor `size` is that file's length and therefore the length of the
download. A recording that grew past `snapshots.rosbag.max_bag_size_mb` is split
across several storage files. The download then hands over the first file the
recording's own metadata names, and fails if that file is missing. It never
serves another file in its place. `x-medkit.storage_files` says how many files
the metadata names, and `size` is the sum of those files, the `total_bytes` of
the recording's manifest, so it exceeds the download's `Content-Length`. See
[the size rule](https://selfpatch.github.io/ros2_medkit/api/rest.html#rest-recording-size-rule) in the REST API reference for the full
statement.

**Rosbag Configuration:**

Rosbag capture is configured via FaultManager parameters. See `config/snapshots.yaml` for full configuration options.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `snapshots.rosbag.enabled` | bool | `false` | Enable/disable rosbag capture |
| `snapshots.rosbag.duration_sec` | double | `5.0` | Ring buffer duration (seconds before fault) |
| `snapshots.rosbag.duration_after_sec` | double | `1.0` | Recording duration after fault confirmed |
| `snapshots.rosbag.topics` | string | `"entity"` | Topic selection: `"entity"` (default; faulting node's topics + `/tf`), `"config"`, `"all"`, or `"explicit"` |
| `snapshots.rosbag.exclude_sensor_topics` | bool | `true` | Auto-exclude image/points/depth/compressed in broad modes (`include_topics` re-adds) |
| `snapshots.rosbag.qos_match` | bool | `true` | Match each topic's publisher QoS for faithful capture |
| `snapshots.rosbag.format` | string | `"mcap"` | Bag format: `"mcap"` (default; opens directly in Foxglove and Lichtblick) or `"sqlite3"`. Neither is privileged - an unavailable plugin falls back automatically to the other one |
| `snapshots.rosbag.auto_cleanup` | bool | `true` | Delete a fault's bag when the fault is cleared. No effect once `snapshots.rosbag.max_bags_per_fault` is anything other than `1`, where the cap governs retention instead |
| `snapshots.rosbag.max_buffer_mb` | int | `256` | Ring-buffer RAM cap (oldest messages drop past it) |
| `snapshots.rosbag.max_bag_size_mb` | int | `50` | Max size per bag file |
| `snapshots.rosbag.max_total_storage_mb` | int | `500` | Total storage limit |

**Enable rosbag capture:**
```bash
ros2 run ros2_medkit_fault_manager fault_manager_node \
  --ros-args -p snapshots.rosbag.enabled:=true \
             -p snapshots.rosbag.duration_sec:=5.0
```

**Playback downloaded rosbag:**

The downloaded file is a bag in itself. Point `ros2 bag` straight at it, with no
unpacking step and no `--storage` flag - rosbag2 reads the storage id out of the
file, so the same two commands work for `.mcap` and for `.sqlite3`.

```bash
# Inspect the downloaded file
ros2 bag info fault_MOTOR_OVERHEAT_1738664999000.mcap

# Play it back
ros2 bag play fault_MOTOR_OVERHEAT_1738664999000.mcap
```

```bash
# The same, for a recording captured with snapshots.rosbag.format: sqlite3
ros2 bag info fault_MOTOR_OVERHEAT_1738664999000.sqlite3
ros2 bag play fault_MOTOR_OVERHEAT_1738664999000.sqlite3
```

A lone storage file needs no `metadata.yaml` beside it: both commands read the
topics, the message count and the duration out of the file itself.

On Humble, reading `.mcap` needs the plugin installed first:
`sudo apt install ros-humble-rosbag2-storage-mcap`.

**Differences from JSON Snapshots:**

| Feature | JSON Snapshots | Rosbag Capture |
|---------|----------------|----------------|
| Data format | JSON (human-readable) | Binary (native ROS 2) |
| Time coverage | Point-in-time (at confirmation) | Time window (before + after) |
| Message fidelity | Converted to JSON | Original serialization |
| Playback | N/A | `ros2 bag play` |
| Query via REST | Yes (structured JSON) | Download only |
| Default | Enabled | Disabled |

### Logging Endpoints

The gateway collects `/rosout` messages and exposes them via REST. Each node's log entries are stored in a per-node ring buffer (default: 200 entries, configurable via `logs.buffer_size` in `gateway_params.yaml`).

**Query parameters for GET /logs:**

| Parameter | Type | Description |
|-----------|------|-------------|
| `severity` | string | Minimum severity filter: `debug`, `info`, `warning`, `error`, `fatal` |
| `context`  | string | Substring filter applied to the logger name |

#### GET /api/v1/components/{component_id}/logs

Returns recent log entries for all nodes under the component's namespace (prefix match). Results are capped at `max_entries` (default: 100, configurable per entity via `PUT /logs/configuration`).

```bash
curl http://localhost:8080/api/v1/components/temp_sensor/logs
curl "http://localhost:8080/api/v1/components/temp_sensor/logs?severity=warning"
```

**Response:**

```json
{
  "items": [
    {
      "id": "log_42",
      "timestamp": "2026-03-03T12:00:00.000000000Z",
      "severity": "warning",
      "message": "Temperature exceeded threshold",
      "context": {
        "node": "powertrain/engine/temp_sensor",
        "function": "publish_temperature",
        "file": "temp_sensor_node.cpp",
        "line": 87
      }
    }
  ]
}
```

#### GET /api/v1/apps/{app_id}/logs

Same as above but for a single app node (exact logger name match).

```bash
curl http://localhost:8080/api/v1/apps/temp_sensor/logs
curl "http://localhost:8080/api/v1/apps/temp_sensor/logs?severity=error&context=engine"
```

#### GET /api/v1/{entity}/{id}/logs/configuration

Returns the current log configuration for the entity.

```bash
curl http://localhost:8080/api/v1/components/temp_sensor/logs/configuration
```

**Response:**

```json
{
  "severity_filter": "debug",
  "max_entries": 100
}
```

#### PUT /api/v1/{entity}/{id}/logs/configuration

Updates the log configuration. Both fields are optional; omitted fields are unchanged.

```bash
curl -X PUT http://localhost:8080/api/v1/components/temp_sensor/logs/configuration \
  -H "Content-Type: application/json" \
  -d '{"severity_filter": "warning", "max_entries": 50}'
```

**Request body:**

| Field | Type | Description |
|-------|------|-------------|
| `severity_filter` | string | Minimum severity stored/returned: `debug`, `info`, `warning`, `error`, `fatal` |
| `max_entries` | integer > 0 | Maximum entries returned by GET /logs for this entity |

**Response:** `204 No Content`.

## Quick Start

### Build

```bash
# From your ROS 2 workspace
colcon build --packages-select ros2_medkit_gateway

# Source the workspace
source install/setup.bash
```

### Run

**Start the gateway:**
```bash
ros2 run ros2_medkit_gateway gateway_node
```

**Or use the launch file:**
```bash
ros2 launch ros2_medkit_gateway gateway.launch.py
```

**Start with HTTPS (auto-generates development certificates):**
```bash
ros2 launch ros2_medkit_gateway gateway_https.launch.py
```

**Start demo nodes:**
```bash
ros2 launch ros2_medkit_integration_tests demo_nodes.launch.py
```

**Test the API:**
```bash
# HTTP
curl http://localhost:8080/api/v1/areas

# HTTPS (skip certificate verification for self-signed)
curl -k https://localhost:8443/api/v1/areas
```

## Configuration

The gateway can be configured via parameters in `config/gateway_params.yaml` or through command-line arguments.

### Parameters

#### Server Configuration

| Parameter                    | Type   | Default     | Description                                                                            |
| ---------------------------- | ------ | ----------- | -------------------------------------------------------------------------------------- |
| `server.host`                | string | `127.0.0.1` | Host to bind the REST server (`127.0.0.1` for localhost, `0.0.0.0` for all interfaces) |
| `server.allow_unauthenticated_remote` | bool | `false` | Let a gateway without authentication bind a non-loopback host. Without it (and without `MEDKIT_JWT_SECRET`) such a gateway exits at start; `MEDKIT_AUTH_DISABLED=1` implies it |
| `server.port`                | int    | `8080`      | Port for the REST API (0 or 1024-65535). `0` = a free port the kernel picks at bind time; the gateway names it in its `ready on` log line |
| `refresh_interval_ms`        | int    | `30000`     | Safety-backstop refresh interval in milliseconds. Primary refresh is graph-event driven; this controls only the periodic forced refresh (range: 100-60000) |
| `data_provider.max_parallel_samples` | int | `8` | Max concurrent topic samples when fetching data (range: 1-256)                                |
| `topic_sample_timeout_sec`   | float  | `2.0`       | Timeout for sampling topics with active publishers (range: 0.1-30.0)                   |
| `fault_manager.namespace`    | string | `""`        | Optional namespace prefix for fault manager services and events (for example `robot1`)  |
| `fault_manager.service_timeout_sec`  | float  | `5.0`       | Timeout for fault manager service calls such as `list_faults` and `get_snapshots`      |

These defaults reflect the recommended values from `config/gateway_params.yaml`.
If the gateway is run without those parameters, the `DataAccessManager` fallback
default is `topic_sample_timeout_sec=1.0`; the parallel-sample concurrency
falls back to the `Ros2TopicDataProvider` default of 8.

#### SSE (Server-Sent Events) Configuration

| Parameter        | Type | Default | Description                                                                |
| ---------------- | ---- | ------- | -------------------------------------------------------------------------- |
| `sse.max_clients` | int  | `2`     | Maximum concurrent SSE connections. Returns 503 when limit reached. Increase `server.http_thread_pool_size` to cover `sse.max_clients + data_provider.cold_wait_cap` when raising this limit. |

#### Native Sampling

The gateway always uses native rclcpp APIs for topic discovery and sampling. This provides significant UX improvements:

- **Instant metadata for idle topics**: Topics without publishers return immediately with metadata (type, schema) instead of waiting for a 3-second timeout
- **Faster discovery**: Uses `node->get_topic_names_and_types()` instead of `ros2 topic list`
- **Reduced external dependencies**: Native APIs for discovery and idle topics. GNU `timeout` is still required for sampling topics with active publishers (install `coreutils` in containers if needed)
- **Better responsiveness**: Robots waiting for commands (many idle topics) respond instantly

CLI is only used for publishing (`ros2 topic pub`), as native publishing requires compile-time type knowledge.

#### CORS Configuration

Cross-Origin Resource Sharing (CORS) settings for browser-based clients. CORS is **enabled automatically** when `allowed_origins` is not empty.

| Parameter                | Type     | Default                      | Description                                                                         |
| ------------------------ | -------- | ---------------------------- | ----------------------------------------------------------------------------------- |
| `cors.allowed_origins`   | string[] | `[]`                         | List of allowed origins (e.g., `["http://localhost:5173"]`). Empty = CORS disabled. |
| `cors.allowed_methods`   | string[] | `["GET", "PUT", "OPTIONS"]`  | HTTP methods allowed for CORS requests                                              |
| `cors.allowed_headers`   | string[] | `["Content-Type", "Accept"]` | Headers allowed in CORS requests                                                    |
| `cors.allow_credentials` | bool     | `false`                      | Allow credentials (cookies, auth headers). Cannot be `true` with wildcard origin.   |
| `cors.max_age_seconds`   | int      | `86400`                      | How long browsers cache preflight response (24 hours default)                       |

#### Authentication Configuration

JWT-based authentication with Role-Based Access Control (RBAC). Authentication is **disabled by default** for backward compatibility.

| Parameter                           | Type     | Default               | Description                                                                 |
| ----------------------------------- | -------- | --------------------- | --------------------------------------------------------------------------- |
| `auth.enabled`                      | bool     | `false`               | Enable/disable authentication. Set to `true` to require auth.              |
| `auth.jwt_secret`                   | string   | (required if enabled) | Secret key for HS256 signing. Must be at least 32 characters.              |
| `auth.jwt_algorithm`                | string   | `HS256`               | JWT signing algorithm: `HS256` (symmetric) or `RS256` (asymmetric).        |
| `auth.token_expiry_seconds`         | int      | `3600`                | Access token lifetime in seconds (range: 60-86400).                        |
| `auth.refresh_token_expiry_seconds` | int      | `86400`               | Refresh token lifetime in seconds (range: 300-604800).                     |
| `auth.max_refresh_tokens_per_client` | int     | `100`                 | Refresh records per client, revoked ones included (1-100000). At the cap a login drops the oldest unrevoked one; when revoked ones fill it, a login answers 429 with `Retry-After`. Revocations of tokens with no login record here have their own count at the same cap; when full, a revoke answers 503 with `Retry-After`. |
| `auth.require_auth_for`             | string   | `write`               | Auth requirement: `none`, `write` (POST/PUT/DELETE only), or `all`.        |
| `auth.issuer`                       | string   | `ros2_medkit_gateway` | JWT issuer claim for token validation.                                     |
| `auth.clients`                      | string[] | `[]`                  | Client credentials in format `client_id:client_secret:role`.               |

#### TLS/HTTPS Configuration

TLS (Transport Layer Security) enables encrypted HTTPS communication. TLS is **disabled by default** for backward compatibility.

| Parameter                    | Type   | Default | Description                                                                 |
| ---------------------------- | ------ | ------- | --------------------------------------------------------------------------- |
| `server.tls.enabled`         | bool   | `false` | Enable/disable TLS. When enabled, server uses HTTPS instead of HTTP.       |
| `server.tls.cert_file`       | string | (required if enabled) | Path to PEM-encoded certificate file.                         |
| `server.tls.key_file`        | string | (required if enabled) | Path to PEM-encoded private key file.                         |
| `server.tls.ca_file`         | string | `""`    | CA bundle. When set, the file must exist; it is checked against client certificates only when `require_client_cert` is true. |
| `server.tls.require_client_cert` | bool | `false` | Require a client certificate signed by `ca_file` (mutual TLS). `ca_file` must then hold at least one CA certificate. |
| `server.tls.min_version`     | string | `"1.2"` | Protocol floor of the server: `"1.2"` or `"1.3"`. With TLS on, any other value stops the start. |

> **Note:** The `server.tls.*` keys are read at start; a runtime set is refused. `require_client_cert: true` needs `server.tls.enabled: true`, or the start stops. With `auth.require_auth_for` `write` or `all` (after the environment is applied), a non-loopback `server.host` and TLS off, the gateway logs a warning at start: client secrets and tokens travel in clear text.

**Roles and Permissions:**

| Role         | Read (GET) | Operations (POST) | Configurations (PUT/DELETE) | Faults (DELETE) |
| ------------ | ---------- | ----------------- | --------------------------- | --------------- |
| `viewer`     | ✅          | ❌                 | ❌                           | ❌               |
| `operator`   | ✅          | ✅                 | ❌                           | ❌               |
| `configurator` | ✅        | ✅                 | ✅                           | ❌               |
| `admin`      | ✅          | ✅                 | ✅                           | ✅               |

### Configuration Examples

**Change port via command line:**
```bash
ros2 run ros2_medkit_gateway gateway_node --ros-args -p server.port:=9090
```

**Change host via launch file:**
```bash
ros2 launch ros2_medkit_gateway gateway.launch.py server_host:=0.0.0.0 allow_unauthenticated_remote:=true
```

Without authentication the gateway binds only a loopback address (protected mode). A non-loopback
`server_host` needs authentication (`MEDKIT_JWT_SECRET` and `MEDKIT_CLIENTS`, or the `auth.*` parameters)
or the opt-out `allow_unauthenticated_remote:=true` (`MEDKIT_AUTH_DISABLED=1` also opts out).

**Enable CORS for local development:**
```yaml
cors:
  allowed_origins: ["http://localhost:5173", "http://localhost:3000"]
  allowed_methods: ["GET", "PUT", "OPTIONS"]
  allowed_headers: ["Content-Type", "Accept"]
  allow_credentials: false
  max_age_seconds: 86400
```

**Enable CORS for production (specific domain):**
```yaml
cors:
  allowed_origins: ["https://dashboard.example.com"]
  allowed_methods: ["GET", "OPTIONS"]
  allowed_headers: ["Content-Type", "Accept", "Authorization"]
  allow_credentials: true
  max_age_seconds: 86400
```

> ⚠️ **Security Note:** Using `["*"]` as `allowed_origins` is not recommended for production. When `allow_credentials` is `true`, wildcard origins will cause the application to fail to start with an exception.

**Use config from another package (`gateway.launch.py`):**

```bash
ros2 launch ros2_medkit_gateway gateway.launch.py \
  config_file:=<your_package>/config/gateway_params.yaml
```

> **Parameter priority:** launch args > `config_file` > packaged defaults. `config_file` overrides only the keys it defines; `server_host`, `server_port`, and `refresh_interval_ms` are launch-arg only and always take precedence.

| Launch Argument       | Default                               | Description                                                                                          |
| --------------------- | ------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| `config_file`         | packaged `config/gateway_params.yaml` | Path to a YAML parameter file applied on top of the packaged defaults.                               |
| `server_host`         | `127.0.0.1`                           | Host to bind the REST server (`127.0.0.1` or `0.0.0.0`). Launch-arg only.                           |
| `allow_unauthenticated_remote` | empty                        | Let the gateway bind a non-loopback `server_host` with authentication off. Empty leaves the `config_file` in charge; `true` and `false` both override it. |
| `server_port`         | `8080`                                | Port for the REST API. Launch-arg only.                                                              |
| `refresh_interval_ms` | `30000`                               | Safety-backstop refresh interval in ms (graph events drive the primary refresh). Launch-arg only.    |
| `cors_allowed_origins` | `http://localhost:3000,http://localhost:5173` | Comma-separated browser origins, matched exactly (`http://127.0.0.1:3000` is not `http://localhost:3000`). A value replaces the defaults; empty disables CORS. With a custom `config_file` and this argument unset, CORS comes from the config files only. |

### Authentication Configuration Examples

**Enable authentication with write-only protection (recommended for development):**
```yaml
auth:
  enabled: true
  jwt_secret: "your_secret_key_at_least_32_chars_long"
  jwt_algorithm: "HS256"
  token_expiry_seconds: 3600
  refresh_token_expiry_seconds: 86400
  require_auth_for: "write"   # GET requests work without auth
  issuer: "ros2_medkit_gateway"
  clients:
    - "admin:admin_secret:admin"
    - "operator:operator_secret:operator"
    - "viewer:viewer_secret:viewer"
```

**Full protection (all endpoints require authentication):**
```yaml
auth:
  enabled: true
  jwt_secret: "your_production_secret_minimum_32_chars"
  jwt_algorithm: "HS256"
  token_expiry_seconds: 1800    # 30 minutes for tighter security
  refresh_token_expiry_seconds: 43200  # 12 hours
  require_auth_for: "all"      # All endpoints require valid token
  issuer: "production_gateway"
  clients:
    - "dashboard:dashboard_secret_key:admin"
    - "monitoring:monitoring_secret:viewer"
```

**Usage with curl:**
```bash
# 1. Get access token
TOKEN=$(curl -s -X POST http://localhost:8080/api/v1/auth/authorize \
  -H "Content-Type: application/json" \
  -d '{"grant_type":"client_credentials","client_id":"admin","client_secret":"admin_secret"}' \
  | jq -r '.access_token')

# 2. Use token for protected endpoints
curl http://localhost:8080/api/v1/components/temp_sensor/data \
  -H "Authorization: Bearer $TOKEN"

# 3. Set a parameter (requires operator+ role)
curl -X PUT http://localhost:8080/api/v1/components/temp_sensor/configurations/rate \
  -H "Authorization: Bearer $TOKEN" \
  -H "Content-Type: application/json" \
  -d '{"value": 5.0}'
```

> ⚠️ **Security Notes:**
> - Store `jwt_secret` securely and never commit it to version control
> - Use environment variables or secure secret management in production
> - RS256 algorithm requires additional setup with public/private key files
> - Client secrets should be generated using cryptographically secure random strings

### TLS/HTTPS Configuration Examples

**Generate development certificates:**

The package includes a helper script to generate self-signed certificates for development:

```bash
# Generate certificates in a certs/ directory
./scripts/generate_dev_certs.sh ./certs

# This creates:
# ./certs/ca.pem           - CA certificate
# ./certs/ca_key.pem       - CA private key (chmod 600)
# ./certs/cert.pem         - Server certificate
# ./certs/key.pem          - Server private key (chmod 600)
# ./certs/client.pem       - Client certificate (for mutual TLS)
# ./certs/client-key.pem   - Client private key (chmod 600)
```

**Basic TLS (HTTPS only):** (TLS does not authenticate clients: with `0.0.0.0` and authentication off, add
`allow_unauthenticated_remote: true` under `server`, or configure authentication.)
```yaml
server:
  host: "0.0.0.0"
  port: 8443
  tls:
    enabled: true
    cert_file: "/path/to/server.crt"
    key_file: "/path/to/server.key"
    min_version: "1.2"
```

**TLS with minimum TLS 1.3 (recommended for new deployments):**
```yaml
server:
  host: "0.0.0.0"
  port: 8443
  tls:
    enabled: true
    cert_file: "/path/to/server.crt"
    key_file: "/path/to/server.key"
    min_version: "1.3"
```

**Mutual TLS (client certificate verification):**
```yaml
server:
  host: "0.0.0.0"
  port: 8443
  tls:
    enabled: true
    cert_file: "/path/to/server.crt"
    key_file: "/path/to/server.key"
    ca_file: "/path/to/ca.crt"
    require_client_cert: true
    min_version: "1.2"
```

**Quick start with HTTPS (auto-generates development certificates):**
```bash
# Start gateway with HTTPS - certificates are generated automatically
ros2 launch ros2_medkit_gateway gateway_https.launch.py

# Custom port
ros2 launch ros2_medkit_gateway gateway_https.launch.py server_port:=9443

# Persist certificates to custom directory
ros2 launch ros2_medkit_gateway gateway_https.launch.py cert_dir:=/home/user/certs

# Use TLS 1.3 only
ros2 launch ros2_medkit_gateway gateway_https.launch.py min_tls_version:=1.3

# Require client certificates signed by the generated CA
ros2 launch ros2_medkit_gateway gateway_https.launch.py require_client_cert:=true
```

**Use config from another package (`gateway_https.launch.py`):**

```bash
ros2 launch ros2_medkit_gateway gateway_https.launch.py \
  config_file:=<your_package>/config/gateway_params.yaml
```

> **Parameter priority:** launch args > `config_file` > packaged defaults. `config_file` overrides only the keys it defines; `cert_dir`, `server_host`, `server_port`, `min_tls_version`, and `refresh_interval_ms` are launch-arg only and always take precedence. The exception is `require_client_cert`, which can only turn mutual TLS on: `require_client_cert:=false` does not turn off a `config_file` that sets `server.tls.require_client_cert: true`.

| Launch Argument       | Default                               | Description                                                                              |
| --------------------- | ------------------------------------- | ---------------------------------------------------------------------------------------- |
| `config_file`         | packaged `config/gateway_params.yaml` | Path to a YAML parameter file applied on top of the packaged defaults.                   |
| `cert_dir`            | `/tmp/ros2_medkit_certs`              | Directory for auto-generated certificates. Launch-arg only.                              |
| `server_host`         | `127.0.0.1`                           | Host to bind HTTPS server. Launch-arg only.                                              |
| `allow_unauthenticated_remote` | empty                        | Let the gateway bind a non-loopback `server_host` with authentication off. Without it such a gateway refuses to start. Empty leaves the `config_file` in charge; `true` and `false` both override it. |
| `server_port`         | `8443`                                | Port for HTTPS API. Launch-arg only.                                                     |
| `min_tls_version`     | `1.2`                                 | Minimum TLS version (`1.2` or `1.3`). Launch-arg only.                                  |
| `require_client_cert` | `false`                               | Require a client certificate (mutual TLS). A `config_file` with `server.tls.require_client_cert: true` turns it on too. Without a `server.tls.ca_file` there, the generated CA signs it: the launch makes `client.pem` and `client-key.pem` in `cert_dir`, again unless that CA signed them and the key is the certificate's, and prints a curl line with them. A `ca_file` the `config_file` sets is the client CA and is never written over or used to sign: with it at `cert_dir/ca.pem` and no `cert.pem`/`key.pem`, the launch stops. |
| `refresh_interval_ms` | `30000`                               | Safety-backstop refresh interval (graph events drive primary refresh). Launch-arg only.  |

**Usage with curl (self-signed certs):**
```bash
# Basic HTTPS (skip verification for self-signed)
curl -k https://localhost:8443/api/v1

# HTTPS with CA verification
curl --cacert ./certs/ca.pem https://localhost:8443/api/v1

# Mutual TLS (require_client_cert: true)
curl --cacert ./certs/ca.pem \
     --cert ./certs/client.pem \
     --key ./certs/client-key.pem \
     https://localhost:8443/api/v1/areas
```

> ⚠️ **Security Notes:**
> - **Never use self-signed certificates in production** - obtain certificates from a trusted CA
> - Protect private key files with restricted permissions: `chmod 600 key.pem`
> - Use TLS 1.3 minimum version when all clients support it
> - Consider using Let's Encrypt for automated certificate management
> - Store certificates outside the source tree and never commit private keys

## Architecture

### Build Layers

The gateway uses two static libraries and a shared library for plugins.

- **`gateway_core`** - the ROS-free layer, defined in `cmake/gateway_core.cmake`. Sources: `src/core/`, the HTTP server and REST server, `src/http/handlers/`, `src/openapi/`, the plugin manager and loader, aggregation, and the script manager. Headers live under `include/ros2_medkit_gateway/core/` and the neighbouring `http/`, `plugins/` and `aggregation/` directories. Links only header-only and C-level externals (cpp-httplib, nlohmann/json, yaml-cpp, tl::expected, jwt-cpp, OpenSSL, SQLite, dl). Carries no rclcpp / rcl_interfaces / message-package dependency.
- **`ros2_medkit_gateway::plugin_support`** - the installed shared library for the ROS lifecycle reader, helper nodes and parameter transport. Plugins such as the graph watchdog use it through `medkit_target_dependencies` with `ros2_medkit_gateway`.
- **`gateway_ros2`** - the ROS adapter layer. Compiles the remaining sources under `src/` and links `gateway_core` and `gateway_plugin_support`. Hosts `GatewayNode` (the `rclcpp::Node` entry point), the ROS transports and providers, runtime discovery, the native topic sampler, and the plugin context of the node (a `CorePluginContext` whose `node()` is the gateway node).

The core compiles and is tested without ROS and without DDS setup. `cmake/gateway_core.cmake` is plain CMake. The ament build includes it by path, and so does `scripts/check_cores_without_ros`, which links `gateway_core`:

```cmake
include(path/to/ros2_medkit_gateway/cmake/gateway_core.cmake)
target_link_libraries(check_cores_without_ros PRIVATE gateway_core)
```

The file takes a target the including build already defines, else `find_package`, else the copy vendored in `src/vendored/` (cpp-httplib, jwt-cpp, tl::expected). An existing `httplib::httplib` target is reused when it is 0.14 or newer and older than 0.20 (or has no version), because 0.20 removed the multipart API the handlers use and versions before 0.14 lack API the gateway uses. `gateway_core` requires C++17 from its consumers (`cxx_std_17` is a public compile feature) and works with CMake 3.16. `-DENABLE_SWAGGER_UI=ON` works in both builds and needs network access and `xxd` at configure time. The check implements `GatewayServices` with minimal stand-ins and starts `RESTServer`. A program that hosts the core names its server through `RestConfig::server_name`, `vendor_name` and `server_version` (`name` and `version` on `GET /`, `vendor_info` on `GET /version-info`, and the OpenAPI title and version). The defaults are the ROS 2 node's values. `scripts/check_cores_without_ros/` builds and runs it on Ubuntu 20.04 with gcc 9, the oldest compiler the cores are checked with.

A program that hosts the core gets the cyclic-subscription samplers and the bulk-data store from the core, and passes the following:

- **Samplers.** `register_builtin_samplers(services)` (`core/builtin_samplers.hpp`) registers `data`, `faults`, `configurations` and `logs` on `services.sampler_registry()`, plus `updates` when `services.update_manager()` is set. Each sampler reads through the same managers and helpers as its GET route. A `data` subscription on an entity a plugin owns reads through that plugin's `DataProvider` (or its `x-plc-data` route), and on any other entity through `services.data_access_manager()` and its `TopicDataProvider`. A collection with no manager behind it answers with the error text of its GET route, not a crash. The host passes `GatewayServices` (it must outlive the samplers) and registers a subscription transport itself, for example `SseTransportProvider`. `GET /` reports `cyclic_subscriptions` true only when a transport and at least one sampler are registered.
- **Bulk data.** `BulkDataConfig` (`core/config.hpp`: `storage_dir`, `max_upload_size`, `categories`, with the defaults of the `bulk_data.*` parameters) and `make_bulk_data_store(config)` (`core/managers/bulk_data_store.hpp`) build the store. The host returns it from `GatewayServices::bulk_data_store()` before it starts `RESTServer`, which sizes the upload limit from it. The `rosbags` category is listed only when `FaultServiceTransport::serves_rosbags()` is true; otherwise a request for it answers 404 like any unknown category. The default is true; a host whose fault manager records no rosbags overrides it. `FaultServiceTransport::delete_rosbag()` has a default that answers unavailable, so a transport without it builds and its rosbag DELETE answers 503. `GET /` reports `bulk_data` true only when a store exists or rosbags are served.
- **Freeze frames.** `make_freeze_frame_capture(config, events, plugins)` (`core/faults/freeze_frame_capture.hpp`) builds a `FreezeFrameCapture`. On a `fault_confirmed` event it reads the data of each reporting source through the same path as `GET /{entity}/data` (`plugin_data_readers()` in `core/data/data_item_reader.hpp`: the plugin's `DataProvider`, else its `x-plc-data` route) and keeps the frames, so the fault detail's `environment_data` carries a `freeze_frame` with the values from the confirmation. The host passes a `FreezeFrameCaptureConfig` (`enabled` = `entity_freeze_frame.enabled`, default true; `max_faults`, default 256 records, the frames of the record captured longest ago are evicted past it; `list_retry_interval`, default 5 s, the wait between two startup fault-list attempts), a `FaultEventSource` (the capture subscribes on construction and its subscription ends on destruction; a source serves several subscribers, so this can be the source the host returns from `GatewayServices::fault_events()`, which the fault SSE stream subscribes to), and the `PluginManager` that owns the entities. The factory returns null when the configuration is disabled or no plugin is loaded. The host returns the capture from `GatewayServices::freeze_frames()` and keeps it alive as long as the services. Optional: a `StandingFaultLister` that lists every fault at start (any status, muted ones flagged; nullopt or a throw when the list could not be read), an `EventsReadyWaiter` that holds the lister until the event feed delivers, and an `EntityFreezeFrameStore` (`core/faults/entity_freeze_frame_store.hpp`; `SqliteEntityFreezeFrameStore` writes a file). Frames belong to a record: the fault code and its owner (the reporting source of a per_source record, `*` for a shared one), read from each of its reporting sources, and `frames_for(fault_code, owner)` answers for one record. The startup catch-up skips a record that correlation mutes, not its code. With a store, each capture is written through with the record's occurrence (`occurrence_count` and `first_occurred`), and the stored frames load on construction and count against the bound. With a lister, no reloaded frame is served before a list has succeeded: another occurrence of its record, or a record the list does not hold, drops the frame, and an empty list keeps every reloaded frame. A list that could not be read is retried every `list_retry_interval`, with one warning, and live confirms are captured in between; a live capture replaces the reloaded frame of its record. With no lister, every reloaded frame is kept and served at once. The catch-up then frames each confirmed, unmuted fault that has no frame, while the bound has room. An entity no plugin serves gets no frame. The ROS 2 node feeds the same class from the fault manager's events topic (`EntityFreezeFrameCapture`) and opens the store from `entity_freeze_frame.storage.path`, or next to `triggers.storage.path` when that is empty.
- **Lock expiry.** `LockReaper(locks, subscriptions, interval_sec, logger)` (`core/managers/lock_reaper.hpp`) calls `LockManager::cleanup_expired()` every `interval_sec` (`LockConfig::cleanup_interval`, default 30, raised to 1 when lower) on a thread it owns. For each expired lock whose scope is empty or includes `cyclic-subscriptions` it removes the cyclic subscriptions of the locked entity. `subscriptions` may be null. The destructor and `stop()` join the thread. Without a reaper a host keeps expired locks until it calls `cleanup_expired()` itself. The ROS 2 node runs the same class.
- **Scripts.** `make_script_host(config, plugin_backend)` (`core/managers/script_manager.hpp`) returns a `ScriptManager` and, when no plugin backend is given and `ScriptsConfig::scripts_dir` is not empty, the `DefaultScriptProvider` (fork/execvp) behind it. `ScriptsConfig` (`core/script_types.hpp`) has the defaults of the `scripts.*` parameters, and `entries` carries predefined scripts. The host returns `host.manager` from `GatewayServices::script_manager()` and keeps the `ScriptHost` alive as long as the services. With neither a backend nor a directory scripts are not supported: the script routes answer 404 `x-medkit-resource-not-supported` and are left out of the capabilities and `/docs`.
- **Aggregation.** `AggregationHost(config, listen_port, mdns_name, logger)` (`core/aggregation/aggregation_host.hpp`) builds the `AggregationManager` from an `AggregationConfig` (the defaults of the `aggregation.*` parameters; the host range-checks values it reads from its own configuration) and, when `announce` or `discover` is set, the mDNS discovery that adds and removes peers and ignores this gateway's own announcements. The host passes `host.manager()` to `RESTServer::set_aggregation_manager()` and calls `host.merge_peers(areas, components, apps, functions)` on every entity refresh, before it fills the entity cache. The call merges the peers' entities into the four vectors, records on each entity the peer its requests are forwarded to (`routed_to`), publishes the routing table and the leaf warnings, and returns the routing table with the peer entities it dropped. Build a `PeerIdIndex` from the served entities and those drops (`make_peer_id_index`) and pass it to `ThreadSafeEntityCache::update_all` with the entities, so a forwarded response is mapped to the ids served here from the same generation. Requests read routing and fan-out targets off the cached entity they validated, not off the published table. It does nothing while there is no peer. Call `host.shutdown()` before `RESTServer::stop()`; only the first call does anything, and after it `merge_peers` returns nothing and no call to a peer starts. The ROS 2 node also calls it from a pre-shutdown callback on its context, so on SIGINT or SIGTERM a refresh that is reading peers stops at its next peer call instead of reading them to the end before the node is destroyed. The node's constructor runs its first refresh without peers, because `main` keeps the signals blocked until startup is done: the tree has the local entities from the first request on, and the first peer merge runs on the executor as soon as it spins, so SIGINT or SIGTERM stops it like any later refresh. A merge first checks the health of every peer, and `/health` lists a peer as `online` once a check of it passes. It then reads each healthy peer, and a peer's entities are served once a merge that read the peer completely has finished; until then their ids answer 404. So while the first read of a peer runs, or while every read of it has failed, `/health` lists the peer `online` and its entities answer 404.
- **Triggers.** `make_trigger_host(config, notifier, conditions, wiring)` (`core/trigger_host.hpp`) builds the `SqliteTriggerStore` and the `TriggerManager`, wires the entity hierarchy, entity existence (by the trigger's entity type) and topic lookups to `wiring.cache`, sets the `faults` and `logs` scope functions and the `logs` restore replay (the `logs` ones read `wiring.log_manager`), and restores persistent triggers. `TriggerHostConfig` has the names and defaults of the `triggers.*` parameters (`enabled`, `max_triggers`, `on_restart_behavior`, `storage_path`), and `data_poll_interval_ms` (default 1000, clamped to 100-60000 ms), which the node does not read. `register_builtin_conditions()` fills the `ConditionRegistry`. The host passes the manager to `RESTServer::set_trigger_handlers()` and returns it from `GatewayServices::trigger_manager()`. A trigger past `max_triggers` answers 503. Where its events come from is chosen by the wiring: `fault_events` (a `FaultEventSource`; it serves several subscribers, so this can be the source the host returns from `GatewayServices::fault_events()`) starts a `TriggerFaultFeed` that subscribes to it and turns each fault event into a `faults` notification, and a fault trigger fires on it. For plugin filters the notification names the same app or external component as the fault stream (`make_fault_owner_resolver`). A bare entity id delivers one change to all its holders. For example, when an external component and a ROS app share the id `temp_sensor`, a report under `temp_sensor/sub` names only the component. Triggers match the record by fault scope. The feed's subscription ends when the host is destroyed. A data trigger reads from `topic_transport` (a `TopicSubscriptionTransport`, the ROS 2 node's choice) when its topic is known, else from `polled_plugins`: a `PollingDataItemSource` that reads the item through `read_plugin_data_item`, as `GET /{entity}/data/{item}` does once per `data_poll_interval_ms`, starting at once. The item name is the trigger `resource` path percent-decoded as the GET path is. It delivers the `data` field of the body (the whole body when there is none), so a trigger `path` is relative to the value, as it is for a topic. A host without topics sets only `polled_plugins`; a host with neither gets data triggers that never fire. The trigger's condition runs on every sample, so `EnterRange` fires once at the crossing and `OnChange` at each difference. An item that cannot be read in a round delivers nothing in that round. Keep the host alive as long as the services. The ROS 2 node uses the same builder with its topic transport and feeds fault triggers through `TriggerFaultSubscriber`, a `Ros2FaultEventSource` under a `TriggerFaultFeed`.
- **Plugin context.** `make_core_plugin_context(services, wiring)` (`core/plugins/core_plugin_context.hpp`) builds the context for plugins from `GatewayServices`: entities and the entity snapshot from `entity_cache()`, locks from `lock_manager()`, faults from `fault_manager()`, samplers from `sampler_registry()`. The host passes it to `PluginManager::set_context()` and keeps it alive as long as the plugins. `CorePluginContextWiring` carries what `GatewayServices` does not: getters for the change notifier and the condition registry (a null getter or a null result gives the plugin a null), a getter for the `AggregationManager` (the fault listings add the peers' faults), a callback for `notify_entities_changed()` (none: the call is ignored) and a sink for notices. The context is a `RosPluginContext`, so `as_ros_plugin_context()` is valid for every plugin, and its `node()` returns null: a plugin that needs ROS checks for it and declines to start. Plugins that use no ROS (a provider, a route, an introspection source) run unchanged. `PluginManager::load_plugins()` loads them from shared objects as on the node. The ROS 2 node derives its context from the same class and overrides only `node()`.
- **Fault-trigger engine.** `make_fault_trigger_host(config, wiring)` (`core/fault_trigger_host.hpp`) builds the threshold-rule engine behind `/apps/{id}/fault-triggers` and the thread that evaluates its rules. `FaultTriggerHostConfig` has the names and defaults of the `fault_triggers.*` parameters (`enabled`, `poll_interval_ms`, raised to 50 ms and capped at `INT_MAX`, `storage_path`). The wiring has the entity cache, the `PluginManager` the rules read their values from (through the plugin's `x-plc-data` route), and the `FaultManager` a crossed rule reports to and clears through. The factory returns null when the configuration is disabled or no plugin is loaded. The host returns the engine from `GatewayServices::fault_trigger_engine()`; without it fault-triggers are not supported: the routes answer 404 `x-medkit-resource-not-supported` and are left out of the capabilities and `/docs`. The engine starts after the REST server, so `turn_off_features_not_running` does not cover it: a host that builds no engine turns `fault-triggers` off itself in `RestConfig::resources` (`resources.turn_off("fault-triggers")`) before it starts `RESTServer`, else the capabilities and the root `/docs` keep listing it and the requests answer 503 `service-unavailable` with `Retry-After: 1` for good, the answer the routes give while the engine is still starting. The ROS 2 node does this when `fault_triggers.enabled` is false or no plugin is loaded. The engine consumes no fault events. The fault it reports confirms in the fault manager and reaches the fault SSE stream, the freeze-frame capture and fault triggers through the host's event source. Destroy the host before the plugins and the fault manager go. The ROS 2 node uses the same builder.
- **Lifecycle.** `RESTServer` takes a `LifecycleStateReader` or null. A host without one passes null. `GET /{entity}/status` then reports `ready` for an online app and `notReady` for an offline one, also when the app exposes the lifecycle services, because graph presence is the only signal left. A component is ready unless every app it hosts is offline. `PUT /{entity}/status/{action}` answers 501 unless a plugin `LifecycleProvider` serves the entity.

The `gateway_node` executable and existing test targets link `gateway_ros2`, so they transitively get both layers from a single dependency. The neutral contract is enforced by two CTest checks:

- `gateway_core_purity` (linter label) - greps `core/` for any ROS-package include and fails on any match.
- `test_gateway_core_smoke` (unit label) - compiles a translation unit that includes a sampling of `core/` headers and links exclusively against `gateway_core` + GTest with no `ament_target_dependencies`. Build failure indicates a transitive ROS coupling that the grep guard might miss.

A third purity gate keeps cpp-httplib out of the plugin ABI. Plugin-facing public headers - the provider interfaces, the `GatewayPlugin` base headers, and the DTOs they include - must not depend on `<httplib.h>`. cpp-httplib is a gateway-internal detail; plugins exchange `nlohmann::json`, typed `dto::` structs, `tl::expected`, and the opaque `PluginRequest`/`PluginResponse` shim across the `.so` boundary, so the gateway and its plugins need not share an httplib version. The httplib-free handler-result vocabulary (`Result`, `NoContent`, `Forwarded`, `ValidatorResult`, `ResponseAttachments`) lives in `http/handler_result.hpp`; only `http/typed_router.hpp` and the handler-internal headers touch httplib. The invariant is enforced by:

- `gateway_plugin_header_purity` (linter label) - runs `scripts/check_headers_httplib_free.sh`, a preprocessor-only scan (`g++ -M -MG`) over the plugin-facing surface that fails on any transitive `httplib.h` dependency. Also wired into the pre-push hook. The build-farm topology (installed gateway, no vendored httplib on the include path) is reproduced locally by `scripts/check_isolated_build.sh`.

### Components

- **Gateway Node**: Main ROS 2 node that runs the REST server
- **Discovery Manager**: Discovers and caches ROS 2 nodes, organizing them into areas and components
- **REST Server**: HTTP server using cpp-httplib
- **Entity Cache**: In-memory cache of discovered areas and components, updated periodically

### Topic-Based Discovery

In addition to standard ROS 2 node discovery, the gateway supports **topic-based discovery** for systems that publish topics without creating discoverable nodes (e.g., NVIDIA Isaac Sim, hardware bridges).

**How it works:**
1. Gateway scans all topics in the ROS 2 graph
2. Extracts unique namespace prefixes (e.g., `/carter1/odom` → `carter1`)
3. Creates virtual "components" for namespaces that have topics but no nodes
4. These components have `"source": "topic"` to distinguish them from node-based components

**Example:** Isaac Sim publishes topics like `/carter1/odom`, `/carter1/cmd_vel`, `/carter2/imu` without creating ROS 2 nodes. The gateway discovers:
- Component `carter1` with topics: `/carter1/odom`, `/carter1/cmd_vel`
- Component `carter2` with topics: `/carter2/imu`

**System topic filtering:** The following topics are filtered out during discovery:
- `/parameter_events`, `/rosout`, `/clock`
- Note: `/tf` and `/tf_static` are NOT filtered (useful for diagnostics)

### Entity Organization

In runtime discovery mode, the gateway maps the ROS 2 graph to the SOVD entity model:

- **Component**: A single host-derived Component is created from `HostInfoProvider` (hostname, OS, architecture). All Apps belong to this Component.
- **App**: Each discovered ROS 2 node becomes an App entity.
- **Function**: The first namespace segment creates a Function entity that groups all Apps under that namespace (e.g., `/powertrain/engine/temp_sensor` and `/powertrain/engine/rpm_sensor` both belong to Function `powertrain`).
- **Area**: Areas are only created from manifest definitions. They are never auto-generated in runtime mode. Use hybrid or manifest-only mode to organize entities into Areas.

```
Runtime mode mapping:
/powertrain/engine/temp_sensor  -> Component: <hostname>, Function: powertrain, App: temp_sensor
/chassis/brakes/pressure_sensor -> Component: <hostname>, Function: chassis, App: pressure_sensor
/body/lights/controller         -> Component: <hostname>, Function: body, App: controller
/standalone_node                -> Component: <hostname>, App: standalone_node
```

### Asset Identity (nameplate) and merge-by-identity

Each Component can carry an **asset identity**: the stable nameplate of the physical
or logical asset it represents (an ECU, PLC, drive, sensor), separate from its runtime
ROS 2 footprint. The model lives in `core/discovery/models/asset_identity.hpp`.

Typed fields (queryable, AAS-mappable) plus a generic `extra` key-value map for
vendor-specific attributes we do not model up front:

| Field | JSON key | AAS Nameplate (IDTA 02006) |
|-------|----------|----------------------------|
| `manufacturer` | `manufacturer` | ManufacturerName |
| `model` (order code) | `model` | ManufacturerProductDesignation |
| `serial_number` | `serialNumber` | SerialNumber |
| `hardware_revision` | `hardwareRevision` | HardwareVersion |
| `firmware_version` | `firmwareVersion` | FirmwareVersion |
| `software_version` | `softwareVersion` | SoftwareVersion |
| `network_endpoint` | `networkEndpoint` | Asset Interface Description (AID) endpoint |
| `role` | `role` | functional role (BoM/usage context) |
| `extra` | `extra` | additional Nameplate properties |

The whole block maps to an Asset Administration Shell later without rework: the asset
itself is the shell (`Component.id` as localId), this block is the **Nameplate** submodel,
the Component hierarchy is the **BoM** submodel, and `network_endpoint` is an **AID** entry.

Identity is emitted under `x-medkit.identity` only when populated, so identity-less
components keep their existing JSON unchanged.

**Why typed fields and a map?** Typed fields are the common, queryable, standard-mappable
attributes; the `extra` map is the escape hatch for vendor keys (rack/slot, MAC, asset tag)
that do not warrant a schema change. Both merge with the same rules.

**Merge-by-identity with provenance.** A single asset is usually described by several
sources (a hand-authored manifest, a live protocol device-info read, runtime discovery).
`merge_identity()` (`core/discovery/identity_merge.hpp`) combines them field by field and
records **per-field provenance** (which source set each field) under `_provenance`.

- **Precedence** is config-driven (`IdentityMergeConfig::source_precedence`, highest first)
  and is deliberately **decoupled from the structural `MergePolicy`**: a manifest can be the
  authoritative *structure* source while a live protocol read is the authoritative *identity*
  source. Authority is ranked on each contributing entity's canonical `Component.source` tag
  ("manifest", "inventory", "plugin", "runtime", "node", "config", or a protocol-class tag a
  provider sets such as "opcua"), **not** the free-form discovery-layer name. Default order:
  protocol device-info (`opcua`, `s7`, `ethernet_ip`, `modbus`, `ads`, `profinet`, and the
  generic `plugin`) > `manifest` > `inventory` (CSV import / manifest `assets:` list) >
  `config` > runtime sources. A higher-authority source overrides a field; lower-authority
  sources only fill gaps; unknown sources rank lowest. Empty values never overwrite.

Components are correlated for merging by `Component.id`; identity is merged whenever two
sources contribute the same Component id (in the discovery pipeline, and gap-filled across
peer aggregation).

The pipeline calls `merge_identity` inside the `IDENTITY` field group for Components, seeding
provenance with the base (highest-priority) layer's source tag. Configure via
`MergePipeline::set_identity_merge_config()`; precedence entries must equal the canonical
`Component.source` values you expect at runtime.

## Demo Nodes

The package includes demo automotive nodes for testing:

| Node              | Namespace               | Description               |
| ----------------- | ----------------------- | ------------------------- |
| `temp_sensor`     | `/powertrain/engine`    | Engine temperature sensor |
| `rpm_sensor`      | `/powertrain/engine`    | Engine RPM sensor         |
| `pressure_sensor` | `/chassis/brakes`       | Brake pressure sensor     |
| `status_sensor`   | `/body/door/front_left` | Door status sensor        |
| `actuator`        | `/chassis/brakes`       | Brake actuator            |
| `controller`      | `/body/lights`          | Light controller          |
| `calibration`     | `/powertrain/engine`    | Calibration service       |

**Launch all demo nodes:**
```bash
ros2 launch ros2_medkit_integration_tests demo_nodes.launch.py
```

## URL Encoding

Topic names in URLs use standard percent-encoding (`%2F`) for the forward slash character:

| ROS 2 Topic Path                | URL Encoding                                |
| ------------------------------- | ------------------------------------------- |
| `/powertrain/engine/temperature`| `powertrain%2Fengine%2Ftemperature`         |
| `/chassis/brakes/command`       | `chassis%2Fbrakes%2Fcommand`                |
| `/body/door/front_left/status`  | `body%2Fdoor%2Ffront_left%2Fstatus`         |

**Example:**
- Topic: `/powertrain/engine/temperature`
- URL: `/api/v1/components/temp_sensor/data/powertrain%2Fengine%2Ftemperature`

> **Note:** Component IDs do not require encoding (they are simple names like `temp_sensor`).
> The leading slash is stripped before encoding.

## Manual API Testing

The gateway serves its OpenAPI description at `http://localhost:8080/api/v1/docs`. Open it in a
browser, or import that URL into any OpenAPI-aware REST client to get every endpoint as a request.

## Multi-Instance Aggregation

Federate multiple gateway instances into a single unified API. A primary gateway merges entities from peer gateways and transparently forwards requests for remote entities.

**Quick Start:**

```yaml
# gateway_params.yaml
ros2_medkit_gateway:
  ros__parameters:
    aggregation:
      enabled: true
      peer_urls: ["http://localhost:8081"]
      peer_names: ["subsystem_b"]
```

```bash
# Start primary gateway with aggregation
ros2 run ros2_medkit_gateway gateway_node --ros-args \
    --params-file gateway_params.yaml

# Query merged entity tree
curl http://localhost:8080/api/v1/components | jq
```

**Key features:**
- **Static peers**: List known gateways in config
- **mDNS auto-discovery**: Zero-configuration peer discovery on local network
- **Type-aware merging**: Areas, Functions, and Components merge by ID; Apps get peer-name prefixes on collision, and so does a remote entity of any type whose ID a local entity of another type holds
- **Transparent forwarding**: Requests for remote entities forwarded to owning peer
- **Graceful degradation**: Unhealthy peers excluded, partial results clearly marked

See the [documentation](https://selfpatch.github.io/ros2_medkit/) for detailed configuration reference and tutorials.

## Testing

### Run Integration Tests

```bash
# Build with tests
colcon build --packages-select ros2_medkit_gateway

# Run tests
colcon test --packages-select ros2_medkit_gateway --event-handlers console_direct+

# View test results
colcon test-result --verbose
```

### Subscription Architecture Regression Gate

All rcl subscription create/destroy calls must go through
`Ros2SubscriptionSlot::create_typed` / `create_generic` (defined in
`ros2_common/`). Calling `node->create_subscription<T>()`,
`create_generic_subscription()`, or `create_callback_group()` anywhere
else triggers the race from issue #375 and SIGSEGVs on Rolling/Lyrical under
concurrent HTTP load.

The regression gate is `scripts/check_no_naked_subscriptions.sh`. It
runs in CI (`quality.yml`) and as a pre-commit hook. If your PR
adds a naked subscription call the gate fails with the file:line,
the class to use instead, and a pointer to
[ros2_subscription_architecture](https://selfpatch.github.io/ros2_medkit/design/ros2_medkit_gateway/ros2_subscription_architecture.html)
for the full rationale and example.

Five legacy call sites are currently on the allowlist
(`sse_fault_handler.cpp`, `trigger_fault_subscriber.cpp`,
`trigger_topic_subscriber.cpp`, `operation_manager.cpp`,
`log_manager.cpp`) pending migration to the slot pattern.

## SOVD Compliance

| Requirement     | Status   | Notes                                                                  |
|-----------------|----------|------------------------------------------------------------------------|
| REQ_INTEROP_076 | verified | `GET /status` - returns entity lifecycle status from cache or provider |
| REQ_INTEROP_077 | open (route registered, returns 501) | `PUT /status/start` route registered; returns 501 until a `LifecycleProvider` plugin registers for the entity |
| REQ_INTEROP_078 | open (route registered, returns 501) | `PUT /status/restart` - same as above                                  |
| REQ_INTEROP_079 | open (route registered, returns 501) | `PUT /status/force-restart` - same as above                            |
| REQ_INTEROP_080 | open (route registered, returns 501) | `PUT /status/shutdown` - same as above                                 |
| REQ_INTEROP_081 | open (route registered, returns 501) | `PUT /status/force-shutdown` - same as above                           |

Requirements 077-081 will be fully verified when a substrate plugin (ROS 2 lifecycle node manager, process supervisor, or container manager) implements the `LifecycleProvider` interface and registers it via the plugin manager.

## License

Apache-2.0
