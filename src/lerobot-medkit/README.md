# lerobot-medkit

Shows a [LeRobot](https://github.com/huggingface/lerobot) policy in
[ros2_medkit](https://github.com/selfpatch/ros2_medkit), next to the ROS 2 robot
it drives. It hooks into the policy from inside LeRobot and reports slow
inference, frozen camera frames and failed rollouts, each on the entity it is
about. Every fault gets a recording that holds the robot's topics and what the
policy got and did.

![How lerobot-medkit hooks in](https://raw.githubusercontent.com/selfpatch/ros2_medkit/main/src/lerobot-medkit/docs/how-it-works.png)

A full example with a simulated SO-101 arm:
[`examples/lerobot-so101`](https://github.com/selfpatch/ros2_medkit/tree/main/examples/lerobot-so101).

## Install

```bash
pip install lerobot-medkit                 # the core: numpy and pyyaml only
pip install "lerobot-medkit[lerobot]"      # with LeRobot 0.7, for lerobot-medkit-rollout
```

Requires Python 3.12 and ROS 2 Jazzy or newer. rclpy, `std_msgs` and
`ros2_medkit_msgs` come from a sourced ROS 2 workspace, not from pip, and rclpy
and LeRobot must run in the same interpreter. On the ros2_medkit side, run the
gateway with its `lerobot` plugin:
`ros2 launch ros2_medkit_lerobot lerobot.launch.py`.

## Use

```bash
lerobot-medkit-config > medkit.yaml        # every key, with its default
lerobot-medkit-rollout --medkit.config=medkit.yaml --robot.id=arm1 <lerobot-rollout arguments>
```

`lerobot-medkit-rollout` is `lerobot-rollout` with the monitor attached at the
start of the strategy's setup, once the policy is loaded and the robot is
connected, or as the strategy fails to construct. A failure from there on is
reported; one while loading the policy or connecting the robot is not. From your
own loop:

```python
import lerobot_medkit

monitor = lerobot_medkit.attach(policy, 'medkit.yaml', robot=robot, postprocess=postprocessor)
...                                        # run the policy as usual
monitor.close()
```

The component is named from the robot's id (`arm1-lerobot`). A robot without an
id needs `component_id`, so two arms of one type never share a component. A bad
configuration raises `ValueError` at `attach()`.

## What you get

| Entity | Id |
|---|---|
| component | `<robot id>-lerobot`: this LeRobot, driving this robot |
| app | `<component>-policy`: the policy it runs |
| app | `<component>-medkit`: lerobot-medkit, watching it |

The entities stay after the process ends, with the apps shown offline, so what
was reported for them can still be read.

| Fault | On | Raised | Passed |
|---|---|---|---|
| `INFERENCE_SLOW` | `<component>-policy` | mean inference time over `window` readings above `max_ms` (default 1000 ms) | mean below `clear_ratio * max_ms` |
| `CAMERA_<NAME>_FROZEN` | the camera's entity | `identical_frames` identical frames in a row (default 30), as the policy received them | the first frame that differs |
| `ROLLOUT_FAILED` | `<component>` | `lerobot-rollout` ends on a failure: an engine traceback, a robot I/O error, an exception or an exit code. A stop by signal is not a failure. | the next run |

A check that starts out fine reports that too, so a restarted process passes a
fault the previous one left raised.

- **Camera entity.** For a camera published by a ROS 2 node, use the node's
  full name (`/so101/so101_sim`) in `frozen_camera.sources`, or let the robot
  plugin give it (`robot.camera_sources`).
- **Several LeRobots on one fault manager.** The fault manager keeps one record
  per code, so give each LeRobot its own `code_prefix`.
- **Policies that don't call `predict_action_chunk` from `select_action`**
  (SmolVLA and three others) need `measure: step` with a `window` of at least
  `n_action_steps`. A warning says so.

Your own loop can report its own faults on the same component:

```python
monitor.pass_fault('EPISODE_FAILED')                        # an attempt starts
monitor.report_fault('EPISODE_FAILED', 'error', 'attempt 3: cube not lifted')
```

From another process, `lerobot_medkit.component_id(config, robot_id=...)` and
`lerobot_medkit.fault_code(config, code)` give the same names, and
`lerobot_medkit.rclpy_transport.RclpyTransport` sends the reports.

## Topics, for the recordings

With `topics.enabled` (the default), these topics appear on the policy app under
`/lerobot/<component id>` (made a valid topic name):

| Topic | Type | What |
|---|---|---|
| `observation/state` | `std_msgs/Float32MultiArray` | the state after LeRobot's preprocessing |
| `observation/images/<name>` | `sensor_msgs/Image` `32FC3` | each camera after preprocessing, downsampled: 1 image/s, 128 KiB/s for all cameras together |
| `action` | `std_msgs/Float32MultiArray` | the action in robot units, as handed to the robot |
| `inference_ms` | `std_msgs/Float32` | the time of each model inference |

They exist only while the policy runs, so record them with
`snapshots.rosbag.topics: all`. The fault manager leaves out topics named like
images; to record them, list them in `include_topics`.

Each run starts new publishers, and what they send before the fault manager's
subscriptions match them is not recorded. So `lerobot-medkit-rollout` holds
LeRobot's loop until the fault manager is found and its subscriptions on these
topics have matched, at most `topics.wait_for_recorder_sec` (10 s; 0: no wait),
with one warning when it gives up. A shutdown signal ends the wait at once. A
fault manager that records none of these topics makes every run wait the full
time: set `wait_for_recorder_sec: 0` there.

## Cost

Mean time per `select_action` of a stand-in policy over 300 steps: Ryzen 7
5800H CPU, rclpy, 30 Hz, two cameras sending identical frames (the worst case
for the frame check):

| | 320x240 | 640x480 |
|---|---|---|
| checks only, topics off | 0.79 ms | 2.09 ms |
| with topics, no subscriber | 1.18 ms | 2.31 ms |
| with topics, all subscribed | 1.45 ms | 2.71 ms |

## How it hooks in

`attach()` wraps three methods every LeRobot `PreTrainedPolicy` has:

| Method | Means | Checked |
|---|---|---|
| `reset()` | a new episode | |
| `select_action(batch)` | one control step | step time, camera frames |
| `predict_action_chunk(batch)` | one model inference | inference time |

Each wrapper calls the original first and returns its result unchanged. An error
inside a check is logged once and never reaches the policy's caller. Reports go
through a queue that keeps their order and retries, so a fault manager that is
down gets them late instead of losing them. The rclpy node runs in its own
context and thread, without signal handlers, and its name starts with `_`, so
runtime discovery does not list it.

The full list of keys, with comments: `lerobot-medkit-config`.

## Tests

```bash
pip install -e ".[test]" && pytest tests   # rclpy tests skip without a sourced ROS 2 workspace
```

CI (`scripts/ci_lerobot_medkit.sh`) builds the sdist and wheel and tests the
installed wheel without ROS. It installs the wheel with only the `[lerobot]`
extra and starts `lerobot-medkit-rollout --help`. It also runs every test in
`ros:jazzy-ros-base` and the example's end-to-end tests, and fails on any
skipped test.

License: Apache-2.0.
