# LeRobot SO-101 example

A simulated SO-101 arm on ROS 2, driven by a LeRobot ACT policy: it picks up a
cube and lifts it. The setup is the one a LeRobot user with a ROS 2 robot runs.
The arm's driver is a ROS 2 node with joint states, joint commands and camera
images on topics, and `lerobot-rollout` drives it through a LeRobot robot
plugin for those topics (`lerobot_robot_so101_ros`, `--robot.type=so101_ros`).

This is the starting point: LeRobot and ROS 2, nothing from ros2_medkit yet.

```
 so101_sim (ROS 2 node, MuJoCo)                lerobot-rollout (one run per attempt)
   ~/joint_states, ~/camera/*/image_raw  --->    robot plugin so101_ros  --->  ACT policy
   ~/joint_command                       <---                            <---
   ~/task_status, ~/reset  <-->  episode_runner (resets the scene, starts and stops lerobot-rollout)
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

You need Docker. The checkpoint comes from the Hugging Face Hub at a pinned revision
(`docker-compose.yml`) and is kept in a volume.

```bash
cd examples/lerobot-so101
docker compose up --build
./scripts/campaign.sh 10           # 10 attempts, appended to results/attempts.jsonl
```

Each attempt is what a person does with a real arm: put the scene back (the runner
resets the simulation), start `lerobot-rollout`, and stop it with Ctrl-C (SIGINT) when the
task is over. The runner logs each attempt, and the output of each `lerobot-rollout` run
goes to `results/logs/`. The command it runs:

```bash
lerobot-rollout --robot.type=so101_ros --robot.id=so101 \
  --policy.path=<repo or directory> --policy.pretrained_revision=<revision> \
  --policy.pretrained_backbone_weights=null --device=cpu --strategy.type=base \
  --fps=50 --return_to_initial_position=false --task="Pick up the red cube and lift it."
```

A clean campaign of 2 attempts in the container (CPU) took 81 s and 70 s per attempt
and lifted the cube in both (seeds 100000 and 100001).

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

Tests: `pip install -e lerobot_robot_so101_ros[test] && pytest lerobot_robot_so101_ros/tests`.
The tests that need rclpy run against a fake driver in a sourced ROS 2 workspace and skip
without one.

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
