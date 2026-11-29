# lerobot-medkit

Puts a LeRobot policy in ros2_medkit, from inside LeRobot. Attached to the
policy (and the robot it drives), it describes the setup over ROS 2, and the
gateway plugin `lerobot` (`src/ros2_medkit_plugins/ros2_medkit_lerobot`) shows
it as entities next to the ROS 2 part of the robot:

| Entity | Id | What it is |
|---|---|---|
| component | `<robot id>-lerobot` | this LeRobot, driving this robot |
| app | `<component>-policy` | the policy it runs |
| app | `<component>-medkit` | lerobot-medkit, watching it |

All three are external entities: their ids are what faults are reported
against. They stay after the process ends (the apps then show offline), so
what was reported for them stays reachable. Used by `examples/lerobot-so101`.
Not on PyPI.

Supported: ROS 2 Jazzy or newer with Python 3.12 (LeRobot 0.7 needs 3.12,
and rclpy and LeRobot must share one interpreter). The core (configuration,
monitor, entities) imports neither rclpy nor torch.

## Use

With `lerobot-rollout`:

```bash
lerobot-medkit-rollout --medkit.config=medkit.yaml <lerobot-rollout arguments>
```

It attaches the monitor right after `lerobot-rollout` has loaded the policy
and connected the robot. The component is named from `--robot.id`; a robot
without an id is refused unless `component_id` is set, since two arms of one
type would otherwise share one component. Remote
inference has no local policy and is not monitored (one warning).

From your own code:

```python
import lerobot_medkit

monitor = lerobot_medkit.attach(policy, 'medkit.yaml', robot=robot)
...                       # run the policy as usual
monitor.close()
```

`robot` is optional; without it, or when the robot has no `id`, set
`component_id`. A bad configuration (unknown key, wrong type, bad id, a
section that is not a mapping) raises `ValueError` at `attach()`, and so does a
missing component id. An empty section is the defaults. To send
through an rclpy node of your own, pass
`transport=lerobot_medkit.rclpy_transport.RclpyTransport(node=my_node)`.

## Configuration

`config/medkit.yaml` lists every key with its default:

```yaml
lerobot_medkit:
  component_id: ""          # empty: <robot id>-lerobot
  transport: rclpy          # rclpy, or none
  rclpy:
    node_name: ""           # empty: _lerobot_medkit_<component id>
    setup_topic: /lerobot_medkit/setup
```

The settings of a backend are in its own section: another backend adds a
section of its own, and the rest of the file stays the same.

## Transport

`Transport` (`transport.py`) has `describe(setup)` and `close()`. The monitor
calls them from LeRobot's control loop, so a backend must not block.

- `rclpy` (`RclpyTransport`): the setup as JSON on `setup_topic`
  (`std_msgs/String`, reliable, transient local, so a gateway started later
  still gets it). Plain rclpy, so any rmw works (DDS, Zenoh, ...). It runs
  in an rclpy context, node and thread of its own, without signal handlers:
  `rclpy.init()` elsewhere in the process, before or after, other monitors,
  and Ctrl-C on `lerobot-rollout` all keep working. The node's name starts
  with `_`, so ros2_medkit's runtime discovery does not list it as an app of
  its own (`filter_internal_nodes`): the plugin's entities stand for it.
- `none`: drops everything.

rclpy and `std_msgs` come from a sourced ROS 2 workspace, not from pip.

## Tests

```bash
pip install -e .[test]
pytest tests
```

The rclpy tests need a sourced ROS 2 workspace; without one they skip. CI
(`.github/workflows/lerobot-medkit.yml`, `scripts/ci_lerobot_medkit.sh`) runs
the ROS-free tests in a plain Python 3.12 image, every test in
`ros:jazzy-ros-base`, and the example's end-to-end tests in its image, and
fails on any skipped test.
