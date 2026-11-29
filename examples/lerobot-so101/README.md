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
| Node | `_lerobot_so101_ros`: the leading `_` hides it from tools that list a robot's nodes |

Options: `--robot.namespace`, `--robot.joint_states_topic`, `--robot.joint_command_topic`,
`--robot.cameras`, `--robot.joints`, `--robot.gripper_limits_rad`, `--robot.node_name`,
`--robot.connect_timeout_s`, `--robot.step_timeout_s` (`lerobot_robot_so101_ros/config.py`).

## Tests

- `lerobot_robot_so101_ros/tests`: the robot plugin, against a fake driver over rclpy.
- `tests/e2e`: the example as a user runs it. Each test starts the launch file, runs
  `lerobot-medkit-rollout` against the ROS 2 simulation with a randomly initialized ACT
  policy (`tests/e2e/random_policy.py`: no download, no GPU) and short episodes, and
  checks its step through the gateway's REST API.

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
