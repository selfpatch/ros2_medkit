# LeRobot SO-101 example

A simulated SO-101 arm on ROS 2, driven by a LeRobot ACT policy that picks up a
cube and lifts it. ros2_medkit shows the ROS 2 side and the LeRobot side in one
entity tree. Each fault lands on the entity it is about and gets its own
recording.

![The wrist camera freezes during an attempt; ros2_medkit raises CAMERA_WRIST_FROZEN on so101_sim, then EPISODE_FAILED on so101-lerobot](docs/frozen-camera.gif)

One real attempt (seed 100000), shown about 7x faster than it ran. The wrist camera was
frozen from step 60 on purpose (`./scripts/inject-camera-fault.sh wrist 60`).
`CAMERA_WRIST_FROZEN` was confirmed on `so101_sim` about 3 s later. The cube was not
lifted, and `EPISODE_FAILED` was confirmed on `so101-lerobot` 3.6 s after the attempt
ended. Each of the two faults has its own recording.

## Run it

```bash
cd examples/lerobot-so101
docker compose up --build                  # gateway on http://localhost:8080 (127.0.0.1 only, no auth)
# in a second terminal:
./scripts/inject-camera-fault.sh wrist 60  # freeze the wrist camera from step 60, as in the GIF
./scripts/campaign.sh 1                    # one attempt, appended to results/attempts.jsonl
./scripts/check-faults.sh                  # after the attempt: every fault, with its entity
./scripts/restore-normal.sh                # cameras back to normal
```

The checkpoint comes from the Hugging Face Hub at a pinned revision. An attempt
is what a person does with a real arm: reset the scene, start `lerobot-rollout`,
and press Ctrl-C when the task is over. In the container (CPU), a clean attempt
took 70-81 s.

## How it fits together

```mermaid
flowchart LR
  subgraph ROS2["ROS 2"]
    sim["so101_sim<br/>MuJoCo SO-101 driver"]
    runner["episode_runner"]
    cammon["camera_monitor"]
  end
  subgraph LR["lerobot-medkit-rollout, one per attempt"]
    robot["robot plugin<br/>so101_ros"]
    policy["ACT policy"]
    mk["lerobot-medkit"]
    robot <--> policy
    policy -.- mk
  end
  subgraph MK["ros2_medkit: lerobot.launch.py"]
    gw["gateway + plugin lerobot"]
    fm["fault manager<br/>one MCAP per fault"]
  end
  sim -- "joint states, images" --> robot
  robot -- "joint command" --> sim
  runner -- "reset" --> sim
  runner -- "start, Ctrl-C" --> LR
  runner -- "EPISODE_FAILED" --> fm
  cammon -- "/diagnostics" --> fm
  mk -- "setup, faults, topics" --> gw
  mk -- "faults" --> fm
  sim -. "runtime discovery" .-> gw
  gw --> rest["REST :8080"]
  fm --> rest
```

The robot's driver is a plain ROS 2 node, and `lerobot-rollout` drives it
through a LeRobot robot plugin (`lerobot_robot_so101_ros`). This is the setup a
LeRobot user with a ROS 2 robot has. The runner starts
[`lerobot-medkit-rollout`](../../src/lerobot-medkit) for each attempt.
ros2_medkit runs unchanged (`ros2 launch ros2_medkit_lerobot lerobot.launch.py`);
the example only sets the server address.

The policy is ACT, trained with LeRobot on 200 demonstrations. It lifts the cube in
about a third of the attempts, so failed attempts are part of the example. A scripted
expert made the demonstrations (`training/expert.py`: inverse kinematics from the
simulator's cube pose, with noise and recoveries). The expert only generates training data.

## In ros2_medkit

| Entity | Id | From |
|---|---|---|
| component | `lerobot-so101` | runtime discovery (the container's host name) |
| app | `so101_sim` | runtime discovery |
| component | `so101-lerobot` | lerobot-medkit (`--robot.id=so101`) |
| app | `so101-lerobot-policy`, `so101-lerobot-medkit` | lerobot-medkit |

The LeRobot entities stay when an attempt ends, with their apps offline, and
they survive a gateway restart. To remove an old setup:
`curl -X DELETE localhost:8080/api/v1/components/<id>/x-medkit-lerobot`.

## Faults

| Code | On | Raised by | When |
|---|---|---|---|
| `EPISODE_FAILED` | `so101-lerobot` | `episode_runner` | the cube is not lifted 5 cm |
| `CAMERA_WRIST_FROZEN`, `CAMERA_OVERHEAD_FROZEN` | `so101_sim` | `camera_monitor` and lerobot-medkit | 10 identical frames in a row |
| `INFERENCE_SLOW` | `so101-lerobot-policy` | lerobot-medkit | the mean of two inferences is above 300 ms |
| `ROLLOUT_FAILED` | `so101-lerobot` | lerobot-medkit | `lerobot-rollout` fails (engine, robot I/O, exception); Ctrl-C is not a failure |

Both detectors report a camera fault on the node that publishes the images, because
the fault belongs to the camera. `episode_runner` passes `EPISODE_FAILED` when each
attempt starts, so each failed attempt confirms it again and gets its own recording.
`occurrence_count` stays 1: the fault manager counts a new occurrence only after a clear.

```bash
./scripts/check-faults.sh                       # every fault, with its entity
./scripts/inject-camera-fault.sh overhead 40    # freeze the overhead camera from step 40
./scripts/inject-slow-inference.sh 500          # +500 ms per inference, from the next attempt
./scripts/restore-normal.sh
```

To make an attempt fail in the robot, set `robot_failure_after_steps` on the runner
(`inference_failure_after` does the same for the model).
`lerobot_so101_example/faulty_rollout.py` injects the failure:

```bash
docker exec lerobot_so101_example bash -c 'source /opt/example_ws/install/setup.bash && \
  ros2 param set /episode_runner robot_failure_after_steps 10'
```

## Recordings

Each confirmed fault gets an MCAP with up to 60 s before it and 2 s after. Each
MCAP holds:

- the robot's ROS 2 topics: joint states and commands, the JPEG camera images,
  the task status and `/diagnostics`;
- what the policy got and did: `/lerobot/example/observation/*` after
  preprocessing, `/lerobot/example/action` in robot units and `/lerobot/example/inference_ms`.

```bash
curl -s localhost:8080/api/v1/components/so101-lerobot/bulk-data/rosbags | jq '.items[] | {id, size}'
curl -s localhost:8080/api/v1/apps/so101_sim/bulk-data/rosbags | jq '.items[] | {id, size}'   # the camera faults
curl -OJ localhost:8080/api/v1/components/so101-lerobot/bulk-data/rosbags/<id>
```

Each run of `lerobot-medkit-rollout` starts new publishers, and what they send
before the fault manager's subscriptions match them is not recorded. So a run
waits for that before its first step: lerobot-medkit for the policy app's topics
(`topics.wait_for_recorder_sec`, 10 s), the robot plugin for its command publisher
(`--robot.match_nodes=[/fault_manager]`, `match_timeout_s`, 10 s). A Ctrl-C ends
lerobot-medkit's wait at once, and the robot plugin's when it comes while
`connect()` runs.

Limits: the fault manager has one buffer, so a fault less than 60 s after
another one gets only the time since that one. A failed attempt (about 100 s on
a laptop CPU) keeps only its last 60 s. The raw cameras (about 14 MB/s) would
shorten every recording to about 35 s, which is why the JPEG images are
recorded instead.

## The robot plugin

`lerobot_robot_so101_ros` is a pip package for LeRobot 0.7 (`--robot.type=so101_ros`):

| | |
|---|---|
| Observation | 6 joint positions (degrees, gripper 0-100 %, as LeRobot's SO-101 follower) and one image per camera |
| Action | joint position targets, sent as `sensor_msgs/JointState` in radians |
| Pairing | joint states and images with the same stamp form one observation; each action carries that stamp |
| Waiting | `get_observation()` waits up to 2 s for a new observation, then repeats the last one (`observation_repeated`, which lerobot-medkit does not count as frozen) |
| First command | `connect()` waits, up to `match_timeout_s` (10 s), until the command publisher has matched every subscription on the command topic, those of `match_nodes` among them (the example passes `/fault_manager`); a shutdown signal at any point in `connect()` ends the wait at once |
| Cameras | `camera_sources`: the node that publishes each camera, read from the ROS graph |

Its options are in `lerobot_robot_so101_ros/config.py`.

## Simulation

[so101-nexus](https://github.com/johnsutor/so101-nexus) 0.12.1 (Apache-2.0),
`MuJoCoPickLift-v1`, on the MuJoCo Menagerie SO-101 model:

| Topic | Type |
|---|---|
| `/so101/so101_sim/joint_states`, `.../joint_command` | `sensor_msgs/JointState` (radians) |
| `/so101/so101_sim/camera/{wrist,overhead}/image_raw` | `sensor_msgs/Image` rgb8 320x240 (+ `/compressed`) |
| `/so101/so101_sim/task_status` | `std_msgs/String` JSON |
| `/so101/so101_sim/reset` | `std_srvs/Trigger` |

The simulation runs in lockstep: it steps only when the command for its last
observation arrives, at about 3 Hz on a laptop CPU. A slow policy makes an
attempt slower but cannot change its outcome.

## The checkpoint

[`selfpatch/lerobot-so101-act`](https://huggingface.co/selfpatch/lerobot-so101-act),
pinned in `docker-compose.yml`. To use your own, put it in `./policy` and run
`POLICY_PATH=/opt/policy POLICY_REVISION= docker compose up`.

To train it on one GPU (about 6 GB):

```bash
cd training
python3 -m venv .venv && . .venv/bin/activate
pip install torch==2.15.0 torchvision==0.29.2 -r ../requirements.txt "lerobot[dataset,training]==0.7.0"
./train.sh ./outputs        # 200 demos, ACT 30k steps, eval on 50 unseen seeds
cp -r outputs/train/checkpoints/last/pretrained_model ../policy
```

| Evaluation, 50 unseen seeds, GPU | Success |
|---|---|
| re-planning every 50 steps (the checkpoint) | 16 / 50 (32 %) |
| every 25 / 100 steps | 13 / 50, 12 / 50 |

Most failures close the gripper about 1 cm from the cube. The cube can be
anywhere in a 29 x 55 cm area, and 200 demonstrations are not enough to place
the gripper more precisely than that.

## Tests

`lerobot_robot_so101_ros/tests` tests the robot plugin against a fake driver.
`tests/e2e` tests the example as a user runs it, with a randomly initialized
ACT policy (no download, no GPU), through the REST API. Both run in the
example's image (CI: `scripts/ci_lerobot_medkit.sh e2e`):

```bash
docker run --rm -v $PWD:/example lerobot-so101 bash -c \
  'source /opt/example_ws/install/setup.bash && pip install pytest && cd /example && \
   pytest lerobot_robot_so101_ros/tests tests/e2e'
```

## Limitations

- Simulation only; not yet run on a real SO-101.
- Lockstep simulation: timing cannot change an outcome.
- The success rate (about a third) is measured on simulated episodes only.
