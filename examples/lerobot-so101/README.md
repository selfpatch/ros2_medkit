# LeRobot SO-101 example

A simulated SO-101 arm on ROS 2, driven by a LeRobot ACT policy: it picks up a
cube and lifts it. The setup is the one a LeRobot user with a ROS 2 robot runs.
The arm's driver is a ROS 2 node with joint states, joint commands and camera
images on topics, and `lerobot-rollout` drives it through a LeRobot robot
plugin for those topics (`lerobot_robot_so101_ros`, `--robot.type=so101_ros`).

On top of that, `lerobot-medkit` (`src/lerobot-medkit`) is attached to the policy: the
runner starts `lerobot-medkit-rollout`, which is `lerobot-rollout` with the monitor.
ros2_medkit runs as a user with a LeRobot of their own runs it,
`ros2 launch ros2_medkit_lerobot lerobot.launch.py`: the stock gateway with its `lerobot`
plugin, which shows the LeRobot side in the entity tree next to the ROS 2 side, the fault
manager and the bridges (`src/ros2_medkit_plugins/ros2_medkit_lerobot`). The example only
sets the server address.

```
 so101_sim (ROS 2 node, MuJoCo)                lerobot-medkit-rollout (one run per attempt)
   ~/joint_states, ~/camera/*/image_raw  --->    robot plugin so101_ros  --->  ACT policy
   ~/joint_command                       <---                            <---  lerobot-medkit
   ~/task_status, ~/reset  <-->  episode_runner                                  |
                                                     /lerobot_medkit/setup       v
 gateway (REST, :8080) <-- runtime discovery (ROS 2 side) + plugin lerobot (LeRobot side)
```

## What is learned and what is scripted

- **Learned:** the policy that drives the arm, ACT trained with LeRobot on 200 demonstrations.
  It lifts the cube in about a third of the attempts (see "The checkpoint"): failed
  attempts are part of the example, not something it hides.
- **Scripted:** the demonstrations. `training/expert.py` reads the cube pose from the
  simulator and uses inverse kinematics, recomputed every step from the measured joints.
  While recording, noise is added to the command the arm executes, and the dataset keeps
  the expert's correction, so the demonstrations include recoveries. It only generates
  training data and never runs in the example.

## Run it

You need Docker. The gateway runs without authentication, so its port is published on
127.0.0.1 only. The checkpoint comes from the Hugging Face Hub at a pinned revision
(`docker-compose.yml`) and is kept in a volume.

```bash
cd examples/lerobot-so101
docker compose up --build          # gateway on http://localhost:8080
./scripts/campaign.sh 10           # 10 attempts, appended to results/attempts.jsonl
```

Each attempt is what a person does with a real arm: put the scene back (the runner
resets the simulation), start `lerobot-rollout`, and stop it with Ctrl-C (SIGINT) when the
task is over. The runner logs each attempt, and the output of each `lerobot-rollout` run
goes to `results/logs/`. The command it runs (`lerobot-rollout` with the same
arguments works the same, without lerobot-medkit):

```bash
lerobot-medkit-rollout --medkit.config=config/lerobot_medkit.yaml --robot.type=so101_ros --robot.id=so101 \
  --policy.path=<repo or directory> --policy.pretrained_revision=<revision> \
  --policy.pretrained_backbone_weights=null --device=cpu --strategy.type=base \
  --fps=50 --return_to_initial_position=false --task="Pick up the red cube and lift it."
```

A clean campaign of 2 attempts in the container (CPU) took 81 s and 70 s per attempt
and lifted the cube in both (seeds 100000 and 100001).

## In ros2_medkit

Runtime discovery shows the ROS 2 side: the host component `lerobot-so101` (the container's
fixed host name) and the app `so101_sim`. The plugin `lerobot` adds what lerobot-medkit
describes:

| Entity | Id |
|---|---|
| component | `so101-lerobot` (from `--robot.id=so101`) |
| app | `so101-lerobot-policy` |
| app | `so101-lerobot-medkit` |

```bash
curl -s localhost:8080/api/v1/components/so101-lerobot/hosts | jq '.items[].id'
curl -s localhost:8080/api/v1/apps | jq '.items[].id'
```

lerobot-medkit's node and the robot plugin's node start with `_`, so runtime discovery
does not list them as apps of their own. The LeRobot entities stay when an attempt ends
and its process exits, with their apps offline, and after a gateway restart (the
plugin's state file). A setup no longer used (a robot id changed) is removed with
`curl -X DELETE localhost:8080/api/v1/components/<id>/x-medkit-lerobot`; while its
lerobot-medkit runs, that is refused (409).

## Faults

Each fault is reported on the entity it is about, and confirms on its first report
(lerobot.launch.py's settings). The code names the fault, the entity says where:

| Fault code | On | Raised by | When |
|---|---|---|---|
| `EPISODE_FAILED` | `so101-lerobot` | `episode_runner` | an attempt ends without the cube lifted 5 cm; the attempt, its start and end are in the description |
| `CAMERA_WRIST_FROZEN`, `CAMERA_OVERHEAD_FROZEN` | `so101_sim` | `camera_monitor` on `/diagnostics` (via `diagnostic_bridge`), and lerobot-medkit | 10 identical frames in a row: on the camera's topic (`camera_monitor`), or as the policy received them (lerobot-medkit) |
| `INFERENCE_SLOW` | `so101-lerobot-policy` | lerobot-medkit | the mean of two inferences above 300 ms |
| `ROLLOUT_FAILED` | `so101-lerobot` | lerobot-medkit | `lerobot-rollout` ends on a failure: its inference engine (the traceback), a robot I/O error, an exception. A stop (Ctrl-C, SIGTERM, a second one while it stops) is not a failure |

A camera fault belongs to the camera: `camera_monitor` and lerobot-medkit both report it
with the full name of the node that publishes the images (`/so101/so101_sim`, which the
robot plugin finds in the ROS graph), not the node that saw the problem. A frozen camera
is one fault, `CAMERA_<NAME>_FROZEN` on `so101_sim`, from both detectors:
`camera_monitor` sends a status only when its view changes (and its first one), so no
repeated OK of its passes a fault lerobot-medkit raised; each passes it when the frames
it sees change again. A failed attempt is a run of the LeRobot policy on this robot, so it
is on the LeRobot component, next to the faults of the camera and the policy in the same
time window. The component also lists its apps' faults.

`EPISODE_FAILED` is passed (a PASSED report) when each attempt starts and failed when it
ends, so a failed attempt confirms the fault again, with its own recording. A clear would
acknowledge it, which is the operator's call. The runner's attempt list (`~/attempts`,
`results/attempts.jsonl`) counts the failed attempts; `occurrence_count` stays 1, since
the fault manager counts a new occurrence only after a clear.

The fault manager keeps one record per code: two LeRobots on one fault manager share
`INFERENCE_SLOW`, `ROLLOUT_FAILED` and `EPISODE_FAILED`, and a PASSED from one heals the
other's. Give each its own `code_prefix` (lerobot-medkit) then.

```bash
./scripts/check-faults.sh                       # every fault, with its entity
./scripts/inject-camera-fault.sh overhead 40    # freeze the overhead camera from step 40
./scripts/inject-slow-inference.sh 500          # +500 ms per model inference, next attempt on
./scripts/restore-normal.sh
curl -s localhost:8080/api/v1/apps/so101_sim/faults?status=all | jq '.items[].fault_code'
```

Slow inference, a robot failure and a model failure are injected by starting the next
attempts through `lerobot_so101_example/faulty_rollout.py`: `lerobot-medkit-rollout` with a
sleep added inside each model inference (`inference_delay_ms`), with the robot's
`send_action` raising `ConnectionError` after some steps (`robot_failure_after_steps`), or
with the model raising `RuntimeError` after some inferences on LeRobot's asynchronous
engine (`inference_failure_after`). Each is a runner parameter:
`ros2 param set /episode_runner robot_failure_after_steps 10`.

## Recordings

The fault manager keeps one recording (MCAP) per confirmed fault, with up to 60 s before
it and 2 s after (`ros2_medkit_lerobot`'s `config/lerobot_params.yaml`). Each recording has
both sides of the fault:

- the robot's ROS 2 topics: joint states and commands, the compressed camera images, the
  task status, `/diagnostics`;
- what the LeRobot policy got and did, from lerobot-medkit on the policy app:
  `/lerobot/so101_lerobot/observation/state` and `/observation/images/<camera>` after
  preprocessing (one 80x60 image per camera per second), `/action` in robot units before
  the robot plugin, and `/inference_ms`.

Each failed attempt confirms `EPISODE_FAILED` again, so each has a recording of its own.
The LeRobot topics exist only while `lerobot-medkit-rollout` runs, so the fault manager
records every topic as it appears (`topics: all`). Topics named like images stay out,
except the four listed in `config/medkit_params.yaml`, the example's only addition to the
shipped settings.

Limits to know:

- The fault manager has one buffer for all faults, and each recording takes all of it:
  a fault that confirms less than 60 s after another one gets only the time since that
  one (a frozen camera and the failed attempt it causes, say).
- A failed attempt at the shipped `max_steps` (300) runs about 100 s on a laptop CPU,
  longer than the 60 s window: its recording holds the last 60 s of it, not its start.
  The attempt's start and end are in the description of `EPISODE_FAILED`.
- The cameras are recorded as JPEG (`image_raw/compressed`), which shows a reflection
  but can blur a single dead pixel. `image_raw` can be listed too, but the buffer has one
  window and one size cap (`max_buffer_mb`, 512) for every topic and drops the oldest
  messages first: the two raw 320x240 cameras at 30 Hz (about 14 MB/s) would shorten the
  whole recording to about 35 s.

```bash
curl -s localhost:8080/api/v1/components/so101-lerobot/bulk-data/rosbags | \
  jq '.items[] | {id, size, codes: ."x-medkit".fault_codes}'
curl -OJ localhost:8080/api/v1/components/so101-lerobot/bulk-data/rosbags/<id>
```

## The robot plugin

`lerobot_robot_so101_ros` is a pip package whose name starts with `lerobot_robot_`, so
`lerobot-rollout` imports it and `--robot.type=so101_ros` works. The most used bridge of
this kind (`ycheng517/lerobot-ros`) is pinned to LeRobot 0.4; this one is written for 0.7.

| | |
|---|---|
| Observation | `<joint>.pos` for the 6 joints (body joints in degrees, gripper 0-100 %, as LeRobot's SO-101 follower) and one image per camera |
| Action | `<joint>.pos`, sent as a `sensor_msgs/JointState` position target in radians |
| Pairing | joint states and images with the same stamp make one observation; each action carries the stamp of the observation it answers |
| Waiting | after an action, `get_observation()` waits up to `step_timeout_s` (2 s) for the next observation, then returns the last one again with one warning |
| rclpy | a context and a thread of its own, without signal handlers: Ctrl-C still reaches `lerobot-rollout` |
| Node | `_lerobot_so101_ros`: the leading `_` keeps it out of runtime discovery |
| Cameras' entities | `camera_sources`: the node that publishes each camera's images, from the ROS graph (looked up again until the graph knows the node) |
| Repeats | `observation_repeated` is true while `get_observation()` returns its last observation again: lerobot-medkit does not count those frames as a frozen camera |

Options: `--robot.namespace`, `--robot.joint_states_topic`, `--robot.joint_command_topic`,
`--robot.cameras`, `--robot.joints`, `--robot.gripper_limits_rad`, `--robot.node_name`,
`--robot.connect_timeout_s`, `--robot.step_timeout_s` (`lerobot_robot_so101_ros/config.py`).

## Tests

- `lerobot_robot_so101_ros/tests`: the robot plugin, against a fake driver over rclpy.
- `tests/e2e`: the example as a user runs it. The session starts the launch file once
  (a few tests restart it), and each test runs the `lerobot-medkit-rollout` attempts it
  needs against the ROS 2 simulation, with a randomly initialized ACT policy
  (`tests/e2e/random_policy.py`: no download, no GPU) and short episodes, and checks its
  step through the gateway's REST API.

Both run in the example's image (CI: `scripts/ci_lerobot_medkit.sh e2e`):

```bash
docker run --rm -v $PWD:/example lerobot-so101 bash -c \
  'source /opt/example_ws/install/setup.bash && pip install pytest && cd /example && \
   pytest lerobot_robot_so101_ros/tests tests/e2e'
```

## Simulation

[so101-nexus](https://github.com/johnsutor/so101-nexus) 0.12.1 (Apache-2.0),
`MuJoCoPickLift-v1`, based on the MuJoCo Menagerie SO-101 model. The topics are the ones a
real SO-101 driver would offer, in radians:

| Topic | Type |
|---|---|
| `/so101/so101_sim/joint_states` | `sensor_msgs/JointState` (6 joints) |
| `/so101/so101_sim/joint_command` | `sensor_msgs/JointState` (6 position targets) |
| `/so101/so101_sim/camera/{wrist,overhead}/image_raw` | `sensor_msgs/Image` rgb8 320x240 (+ `/compressed`) |
| `/so101/so101_sim/task_status` | `std_msgs/String` JSON |
| `/so101/so101_sim/reset` | `std_srvs/Trigger`, starts the next episode |

The simulation runs in lockstep: it steps only when the command for its last observation
arrives. A slow policy therefore makes attempts slower, but cannot change their outcome.
The loop runs as fast as the simulation renders (about 3 Hz on a laptop CPU), and
`lerobot-rollout` warns that it is slower than `--fps`. While it waits for a command, the
simulation publishes its current observation again every second, with the same stamp, like
a driver that keeps streaming while the arm holds still.

## The checkpoint

The example loads `selfpatch/lerobot-so101-act` from the Hugging Face Hub at the revision
pinned in `docker-compose.yml`. To use one you trained, mount it and point to it:

```bash
POLICY_PATH=/opt/policy POLICY_REVISION= POLICY_DIR=./policy docker compose up
```

To train it on one GPU (about 6 GB is enough):

```bash
cd training
python3 -m venv .venv && . .venv/bin/activate
pip install torch==2.15.0 torchvision==0.29.2 -r ../requirements.txt "lerobot[dataset,training]==0.7.0"
./train.sh ./outputs
cp -r outputs/train/checkpoints/last/pretrained_model ../policy
```

`train.sh` records 200 successful demonstrations from the scripted expert (seeds 0 and up),
trains ACT for 30,000 steps, and evaluates it on 50 episodes with seeds from 100000, which
training never sees. The policy re-plans every 50 steps (`n_action_steps` in the
checkpoint's `config.json`).

Measured for the checkpoint used here:

| Run | Success |
|---|---|
| `eval_policy.py`, 50 unseen seeds, GPU | 16 / 50 (32 %) |
| Same, re-planning every 25 / 100 steps | 13 / 50, 12 / 50 |

Most failures close the gripper about 1 cm away from the cube: the cube can appear
anywhere in a 29 x 55 cm area, and 200 demonstrations do not teach the policy to place
the gripper more precisely than that.

## Limitations

- Simulation only; not yet run on a real SO-101.
- Lockstep: timing cannot change an outcome here.
- The success rate of the policy (about a third) is measured on simulated episodes only.
