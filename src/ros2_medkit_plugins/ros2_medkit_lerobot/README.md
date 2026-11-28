# ros2_medkit_lerobot

Gateway plugin `lerobot`: puts each LeRobot that
[lerobot-medkit](../../lerobot-medkit) watches in the entity tree. lerobot-medkit
describes its setup on a ROS 2 topic; the plugin turns each description into an
external component with external apps:

| Entity | Id (from lerobot-medkit) | |
|---|---|---|
| component | `so101-lerobot` | the LeRobot, driving the robot `so101` |
| app | `so101-lerobot-policy` | the policy |
| app | `so101-lerobot-medkit` | the monitor |

External entities own their bare id in the fault scope (`fault_scope.cpp`): a
fault reported with `source_id` = one of these ids is listed on that entity and
rolls up to the component. In `runtime_only` discovery the gateway serves plugin
entities directly, so no manifest is needed.

## Configuration

```yaml
plugins: ["lerobot"]
plugins.lerobot.path: "<install>/lib/ros2_medkit_lerobot/libros2_medkit_lerobot.so"
plugins.lerobot.topic: "/lerobot_medkit/setup"   # default
plugins.lerobot.max_setups: 64                   # 1 to 1024
plugins.lerobot.max_apps: 16                     # per setup, 1 to 256
plugins.lerobot.max_topics: 64                   # per app, 0 to 1024
plugins.lerobot.max_bytes: 65536                 # per description, 1024 to 1048576
plugins.lerobot.state_file: ""                   # where to keep the setups; empty: memory only
```

An integer out of range becomes the nearer bound, and anything else keeps the
default, each with a warning.

## Behaviour

- The subscription is reliable and transient local, depth 64: a gateway that
  starts after the monitor still gets every monitor's description.
- A description is JSON, `version` 1: `node` (the describing node), `component`
  (`id`, `name`, `description`) and `apps` (`id`, `name`, `description`,
  `topics`). Ids follow the gateway's entity id rule (1 to 256 of `A-Z a-z 0-9 _ -`),
  topics must be absolute. One that breaks a rule or a bound is ignored whole,
  with one warning per component and reason; the previous description of that
  component stays.
- A description with the same component id replaces the earlier one. An app id
  another component already has, or a component id that is another component's
  app, is refused: an id names one entity.
- An app is online while the node that described it is in the ROS 2 graph. When
  the process ends, the component and its apps stay (offline), so the faults
  reported for them stay reachable. With `state_file`, the descriptions are
  written there (whole, to a temporary file renamed over it) when one is added
  or changes, and read back at start: the entities then also stay across a
  gateway restart. Without it they go when the gateway restarts.
- Unknown keys are ignored, so a newer lerobot-medkit can add some.

## Tests

`test_setup_registry` covers the parser, the bounds at their limit, id clashes,
replacement and the online flag, without ROS. `examples/lerobot-so101/tests/e2e`
runs the plugin in a real gateway against `lerobot-medkit-rollout`.
