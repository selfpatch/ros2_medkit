# ros2_medkit_sovd_service_interface

Gateway plugin exposing medkit entity data via ROS 2 services. Enables ROS 2 nodes (e.g. VDA 5050 agent, BT.CPP, PlotJuggler) to access SOVD diagnostics without HTTP.

## Services

| Service | Type | Description |
|---------|------|-------------|
| `/medkit/list_entities` | `ros2_medkit_msgs/srv/ListEntities` | List all discovered entities (apps, components, areas) |
| `/medkit/list_entity_faults` | `ros2_medkit_msgs/srv/ListFaultsForEntity` | Get faults for a specific entity |
| `/medkit/get_entity_data` | `ros2_medkit_msgs/srv/GetEntityData` | Get entity topic data |
| `/medkit/get_capabilities` | `ros2_medkit_msgs/srv/GetCapabilities` | Get SOVD capabilities for an entity |

Service prefix is configurable via `plugins.sovd_service_interface.service_prefix` parameter (default: `/medkit`).

`list_entity_faults` answers one `Fault` per fault record in the entity's scope. Each carries the record's `owner` as the fault manager sets it: the reporting source of a `per_source` record, `*` for a shared one. Pass it as `source_id` to the fault manager's single-record services.

The three entity-scoped services (`list_entity_faults`, `get_entity_data`, `get_capabilities`) take an `entity_id`
alone: their requests carry no entity type. An id is unique within its entity type only, so an id held by more than
one entity (an app and a component sharing it, say) is refused: `success` is false and `error_message` names the
types holding it. An id one entity holds is answered for that entity.

A manifest cannot declare one id under two types: the manifest validator refuses it. An id is shared when
runtime, plugin or peer entities mix with the manifest's, for example an undeclared node named like a manifest
component. Runtime discovery alone shares one too: a node named like the first segment of its namespace
(`/powertrain/powertrain`) gives an app and a function of one id. The REST API names the entity type in its routes (`/apps/{id}/faults`, `/components/{id}/faults`), so a
client reaches each of those entities there.

`get_entity_data` returns JSON keyed by full topic name, with the sampled message as each value.
An empty `data_keys` requests all associated topics; an explicit list must contain only topics
associated with the entity. Duplicate keys are sampled once. Sampling uses the gateway's topic
provider with a one-second timeout per batch of samples. If a sample is unavailable, the response
contains any available samples, `success=false`, and an error naming the missing topics.
An entity with no topics returns an empty JSON object and succeeds. The service samples the local
topic transport; entities with peer-owned members are refused rather than sampling potentially unrelated
local topics. Remote gateway forwarding and plugin-defined data items are not supported.

## Usage

Load as a gateway plugin:

```bash
ros2 run ros2_medkit_gateway gateway_node --ros-args \
    -p "plugins:=[\"sovd_service_interface\"]" \
    -p "plugins.sovd_service_interface.path:=/path/to/libsovd_service_interface.so" \
    -p "plugins.sovd_service_interface.service_prefix:=/medkit"
```

## Tests

```bash
colcon test --packages-select ros2_medkit_sovd_service_interface
```
