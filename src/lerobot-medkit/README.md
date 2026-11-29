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
what was reported for them stays reachable. From inside LeRobot, it reports
slow inference, frozen camera frames as the policy received them, and a
rollout that ends on a fault, each on the entity it is about. Used by
`examples/lerobot-so101`. Not on PyPI.

Supported: ROS 2 Jazzy or newer with Python 3.12 (LeRobot 0.7 needs 3.12,
and rclpy and LeRobot must share one interpreter). The core (configuration,
monitor, entities) imports neither rclpy nor torch.

## Use

With `lerobot-rollout`:

```bash
lerobot-medkit-rollout --medkit.config=medkit.yaml <lerobot-rollout arguments>
```

It attaches the monitor right after `lerobot-rollout` has loaded the policy
and connected the robot, with the policy's postprocessor for the action topic. The
component is named from `--robot.id`; a robot without an id is refused unless
`component_id` is set, since two arms of one type would otherwise share one
component. Remote
inference has no local policy and is not monitored (one warning).

From your own code:

```python
import lerobot_medkit

monitor = lerobot_medkit.attach(policy, 'medkit.yaml', robot=robot, postprocess=postprocessor)
...                       # run the policy as usual
monitor.close()
```

`robot` is optional; without it, or when the robot has no `id`, set
`component_id`. A bad configuration (unknown key, wrong type, bad id, a
section that is not a mapping) raises `ValueError` at `attach()`, and so does a
missing component id. An empty section is the defaults. To send
through an rclpy node of your own, pass
`transport=lerobot_medkit.rclpy_transport.RclpyTransport(node=my_node)`.

## How it hooks in

`attach()` wraps three methods every LeRobot policy (`PreTrainedPolicy`) has
and every LeRobot loop calls (`lerobot-rollout`'s inference engines,
`lerobot-record`, `lerobot-eval`, `predict_action`):

| Method | Means | Checked |
|---|---|---|
| `reset()` | a new episode | |
| `select_action(batch)` | one control step | step time, camera frames |
| `predict_action_chunk(batch)` | one model inference | inference time |

The wrappers call the original first and return its result unchanged. Each
check runs on its own: an error inside one is logged once (and counted in a
warning at `close()`), and reaches neither the other checks nor the policy's
caller. In lerobot 0.7, 23 policies call `predict_action_chunk` from
`select_action` (read from their source; ACT and diffusion were run). SmolVLA,
gaussian_actor, lingbot_va and longwam do not: use `measure: step` with a
window of at least `n_action_steps` for them (one warning says so).
lerobot's chunk and RTC engines call `predict_action_chunk` from their own
thread; their frames and inference time are checked there.

## Faults

The code names the fault and the entity it is reported on (`source_id`) says
where it is, so a fault has the same code on every robot, and one frozen camera
gives one code from every detector that watches it (the example's
`camera_monitor` reports `CAMERA_<NAME>_FROZEN` too). `code_prefix`, when set,
goes in front of each code with `_`.

The fault manager keeps one record per code, not one per entity: LeRobots on
one fault manager (with the same prefix) share each code, and a PASSED from one
heals the fault another raised (a run that attaches passes `ROLLOUT_FAILED`,
for example). Until the fault manager keeps a record per source, give each
LeRobot its own `code_prefix` when several share a fault manager.

| Code | On | Raised | Passed |
|---|---|---|---|
| `INFERENCE_SLOW` | `<component>-policy` | mean time over `window` readings above `max_ms` | mean below `clear_ratio * max_ms` |
| `CAMERA_<NAME>_FROZEN` | the camera's entity | `identical_frames` identical frames in a row on `observation.images.<name>` | first frame that differs |
| `ROLLOUT_FAILED` | `<component>` | `lerobot-rollout` ends on a failure once attached: the inference engine's traceback, the robot's first I/O failure (`hardware_failure`), the exception, or the exit code, in the description. A stop is not a failure: once a shutdown signal (SIGINT, SIGTERM, SIGHUP, SIGQUIT) has arrived, the end of the run is not reported, unless the inference engine recorded a terminal fault | the next run of the component |

The source id a camera fault is reported with is `frozen_camera.sources[<name>]`
when set, else what the robot names (`robot.camera_sources`, a camera name to
source id map: the example's robot plugin gives the node that publishes each
camera's images), else the component. For a camera published by a ROS 2 node,
the value must be the full name of that node (`/so101/so101_sim`): the gateway
lists a fault on a ROS 2 app only for its full node name, so with the node name
alone (`so101_sim`) the fault is on no entity and only in `/faults`. For an
entity of the gateway that is not a ROS 2 node (a plugin's), it is the entity id. Frames the robot marks as a repeat of its last
observation (`robot.observation_repeated`: a stalled driver) are not counted.
With an engine that calls `predict_action_chunk` without `select_action`
(LeRobot's asynchronous engine), the frames are checked once per inference,
so `identical_frames` counts inferences there: with ACT's 50-step chunks at
30 Hz, 30 identical inferences are about 50 s.
Each check also reports its first state when it is fine, so a process that
restarts passes a fault the previous one left raised: slow inference after its
first full window, a camera once two frames in a row differ. A first frame
alone is not reported: a run that starts on a camera that is still frozen
leaves the fault raised (by an earlier run, or by another detector of the
same camera) as it is.

Both checks are on in the shipped config, at values that only a clearly
broken input reaches: a mean inference above 1000 ms, 30 identical frames.

- **Slow inference.** `measure: chunk` times each model inference.
  `measure: step` times each `select_action`, which is what the control loop
  waits for. With a chunked policy most steps only pop a queue: a step mean
  over fewer than `n_action_steps` steps rises and falls with each inference
  (the monitor warns at `attach()`). Use `chunk` for a slow model, `step` with
  a window of at least `n_action_steps` for a slow loop. One ACT inference took
  79-90 ms on a laptop CPU.
- **Frozen camera.** A camera slower than the control loop repeats frames on
  purpose (15 fps at 30 Hz: 2 in a row): set `identical_frames` well above that
  ratio. Two image keys that map to the same code (`wrist-left`,
  `wrist_left`) are refused with an error; the second is not checked.
- **Cost.** Every frame of every step is copied and compared with the last one.
  Measured on a Ryzen 7 5800H CPU, identical frames (the worst case), mean over
  300 steps: +0.7 ms per step with 2 cameras at 320x240, +2.0 ms at 640x480
  (float32). The topics add their own cost (see "Topics, for the recordings").

## Topics, for the recordings

With `topics.enabled` (the default), what the policy got and did goes on
topics of the policy app, under `topics.namespace` (default
`/lerobot/<component id as a topic name>`), and the gateway plugin lists them
on that app. Each part of a name is made a valid ROS 2 token: characters
other than A-Z a-z 0-9 `_` become `_`, a leading or trailing `_` is dropped
(a leading one would hide the topic: camera `_wrist` gives
`observation/images/wrist`), and a part that starts with a digit gets `id_` in
front (`--robot.id=101`: `/lerobot/id_101_lerobot`, camera `wrist-left`:
`observation/images/wrist_left`); two keys that give one topic publish the
first only, with one error.


| Topic | Type | What |
|---|---|---|
| `observation/state` | `std_msgs/Float32MultiArray` | the state as the policy got it, after LeRobot's preprocessing |
| `observation/images/<name>` | `sensor_msgs/Image` `32FC3` | each camera, after preprocessing, at most once per `image_period_sec`, taken down to fit `image_bytes_per_sec` |
| `action` | `std_msgs/Float32MultiArray` | the action in robot units, before the robot plugin turns it into a command: with lerobot-medkit-rollout, what LeRobot's inference engine handed the robot (sync and asynchronous engine alike); with `attach()`, what `select_action` returned, through `postprocess` |
| `inference_ms` | `std_msgs/Float32` | the time of each model inference |

A fault manager that records these next to the robot's ROS 2 topics has both
sides of a fault in one MCAP (the example does). The topics exist only while
the policy runs: record them with a mode that subscribes to topics as they
appear (`snapshots.rosbag.topics: all`), not a fixed list.

The observation comes from `select_action`, or, with an engine that calls
`predict_action_chunk` without it (LeRobot's asynchronous engine,
`--inference.type=rtc`), from that call, on the engine's thread. The engine's
warmup inferences, whose actions it throws away, are neither published nor
timed.

A processed image is float32 because it is what the policy got: after
LeRobot's normalization its values are no longer 0-255 pixels, and the
recording shows them as the model saw them. That is 3.7 MB for one 640x480
frame, so each camera
sends at most one per `image_period_sec` (1 s), only while something
subscribes, every n-th row and column (n as small as fits), taken on the
tensor before it is copied: all cameras together stay under
`image_bytes_per_sec` (128 KiB/s, 7.5 MiB a minute). With two 640x480
cameras that is one 80x60 image of each per second. The fault manager's
sensor filter drops topics named like images (`exclude_sensor_topics`): list
the LeRobot image topics in `include_topics` to record them.

- **Cost.** Measured on a Ryzen 7 5800H CPU, rclpy, 30 Hz, two cameras sending
  identical frames, the shipped config otherwise, mean per `select_action` of a
  stand-in policy over 300 steps. Topics off (the frozen-camera check only):
  0.79 ms at 320x240, 2.09 ms at 640x480. With the topics, nothing subscribed:
  1.18 ms and 2.31 ms; a subscriber on every topic: 1.45 ms and 2.71 ms. The
  slowest single step was 33 ms.

### Report what your own loop knows

A failed attempt, say, belongs on the LeRobot component, next to what the
monitor reports. In the process that runs the policy:

```python
monitor.pass_fault('EPISODE_FAILED')                          # an attempt starts
monitor.report_fault('EPISODE_FAILED', 'error', 'attempt 3: cube not lifted')
```

From another process, such as one that starts `lerobot-rollout` for each
attempt (the example's episode runner), name the component the same way the
monitor does, from the rollout's robot id and lerobot-medkit config:

```python
import lerobot_medkit
from lerobot_medkit.rclpy_transport import RclpyTransport

config = lerobot_medkit.load('medkit.yaml')                      # --medkit.config
component = lerobot_medkit.component_id(config, robot_id='so101')  # --robot.id: so101-lerobot
code = lerobot_medkit.fault_code(config, 'EPISODE_FAILED')       # code_prefix applied
faults = RclpyTransport(node=my_node)                            # queued, retried, in order
faults.pass_fault(code, component)                              # an attempt starts
faults.report_fault(code, 'error', 'attempt 3: cube not lifted', component)
```

`component_id()` replaces what an entity id does not allow (`arm/a` gives
`arm_a-lerobot`) and refuses an empty robot id, like `attach()`.
`pass_fault` sends PASSED: the fault heals, and the next FAILED confirms it
again with a recording of its own. It is not a clear: in ros2_medkit a clear
(`/fault_manager/clear_fault`) is the operator's acknowledgement.

## Configuration

`config/medkit.yaml` lists every key with its default:

```yaml
lerobot_medkit:
  component_id: ""          # empty: <robot id>-lerobot
  code_prefix: ""           # before every code, with _; empty: none
  transport: rclpy          # rclpy, or none
  rclpy:
    node_name: ""           # empty: _lerobot_medkit_<component id>
    setup_topic: /lerobot_medkit/setup
    report_service: /fault_manager/report_fault
  slow_inference: {max_ms: 1000.0, measure: chunk, window: 3, clear_ratio: 0.8, severity: warn}
  frozen_camera: {identical_frames: 30, severity: error, sources: {}}
  topics: {enabled: true, namespace: "", image_period_sec: 1.0, image_bytes_per_sec: 131072}
```

A bad value (unknown key, wrong type, out of range) raises `ValueError` at
`attach()`.

The settings of a backend are in its own section: another backend adds a
section of its own, and the rest of the file stays the same.

## Transport

`Transport` (`transport.py`) has `describe(setup)`, `report_fault(code,
severity, description, source)`, `pass_fault(code, source)`,
`publish_array`, `publish_image`, `publish_number`, `flush()` and `close()`. The
monitor calls them from LeRobot's control loop, so a backend
must not block.

- `rclpy` (`RclpyTransport`): the setup as JSON on `setup_topic`
  (`std_msgs/String`, reliable, transient local, so a gateway started later
  still gets it). Plain rclpy, so any rmw works (DDS, Zenoh, ...). It runs
  in an rclpy context, node and thread of its own, without signal handlers:
  `rclpy.init()` elsewhere in the process, before or after, other monitors,
  and Ctrl-C on `lerobot-rollout` all keep working. The node's name starts
  with `_`, so ros2_medkit's runtime discovery does not list it as an app of
  its own (`filter_internal_nodes`): the plugin's entities stand for it.
  Faults go to `ros2_medkit_msgs/srv/ReportFault` with the entity as
  `source_id`. Reports are queued and sent in order, so faults seen while the
  fault manager is down are reported late, not lost:
  - a refused report (`accepted` false) is sent again every `retry_sec`, at
    most `max_attempts` times, then dropped with a warning;
  - a report still unanswered when the service disappears goes to the next
    fault manager. One unanswered for `ack_timeout_sec` (30 s) is sent again:
    if the first copy was only late, the event is counted twice;
  - nothing is sent in the first `settle_sec` (1 s) after the service
    appears: the graph lists it before its request topic is matched, and a
    request sent then was lost (seen in a test: delivered only after the 30 s
    ack timeout);
  - the queue keeps the newest `max_pending` reports;
  - each problem is logged once when it starts and once when it ends.
- `none`: drops everything.

rclpy, `std_msgs` and `ros2_medkit_msgs` come from a sourced ROS 2
workspace, not from pip.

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
