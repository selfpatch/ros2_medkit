# Offline mission example

A simulated solar farm in Gazebo and an inspection robot with ROS 2 Jazzy. The robot drives
along row 17, up a slope and over rough ground.

![The robot on the path beside row 17, behind it the depot with two charging stations](docs/field.jpg)

This is the first part of the example: the field and a robot that drives. The inspection
camera, the missions without a network and ros2_medkit follow, see
[#1039](https://github.com/selfpatch/ros2_medkit/issues/1039) to
[#1045](https://github.com/selfpatch/ros2_medkit/issues/1045).

## Run it

You need Linux, Docker with Compose, and about 6 GB of free disk space. No graphics card.

```bash
cd examples/offline_mission
docker compose up --build        # the field and the robot, without a window
# in a second terminal:
docker compose exec robot /entrypoint.sh ros2 run offmission_robot drive_row           # up the slope, 100 s
docker compose exec robot /entrypoint.sh ros2 run offmission_robot drive_row --to -2   # backwards to the depot
```

With a window that follows the robot (X11 or XWayland), start it with `./window.sh --build`
instead. `docker compose --profile window down` stops everything.

The lamp on the mast is yellow while the robot waits for its sensors or after Ctrl-C, green
while it drives and after it arrived, and red when it gave up.

### Detail

The default is `DETAIL=low`: flat colours, no shadows, no grass, and a smaller picture of the
front camera. The physics, the robot and the LiDAR are the same. The picture above has
`DETAIL=high`, which needs a graphics card.
With an NVIDIA card, `nvidia.sh` gives it to the containers, also without the NVIDIA
container runtime:

```bash
./nvidia.sh                      # writes compose.nvidia.yaml, again after a driver update
export COMPOSE_FILE=compose.yaml:compose.nvidia.yaml
./window.sh --build
```

The simulation has to run at real speed, because the length of a recording depends on the
clock of the computer. Measured during the drive up row 17, on a laptop with 16 threads and an
RTX 3060:

| Drawn by | Detail | Window | Simulation speed | LiDAR scans per second |
|---|---|---|---|---|
| CPU | low | no | 0.98 | 9.8 |
| CPU, limited to 4 cores | low | no | 0.99 | 9.9 |
| CPU | high | no | 0.79 | 7.9 |
| NVIDIA | high | yes | 1.00 | 10.0 |

## What is in it

| Folder | Content |
|---|---|
| `assets/` | The layout of the field (`field.py`), the models and the scripts that make them |
| `sim/` | Writes the Gazebo world and starts the simulator and its window |
| `src/offmission_drive` | ros2_control hardware component: one motor controller for each side |
| `src/offmission_robot` | Robot description, controllers, bridge to the sensors, `drive_row` |
| `src/offmission_sim` | Gazebo side: grip of the tyres, watchdog of the drive, status light |

Gazebo never gets a speed for the robot. The motor controllers work out a current from the
requested and the measured wheel speed, and Gazebo gets the torque that this current makes.
So the slope shows up in the data: about 0.8 A on the flat part and 3.8 A on the slope.
When the software of the robot crashes, the wheels get no torque after a second. The robot has
no brakes yet, so on the slope it then rolls back.

| Topic | Content |
|---|---|
| `/cmd_vel` | Requested speed (`TwistStamped`), the wheels stop 0.5 s after the last one |
| `/scan`, `/imu`, `/gnss`, `/front_camera/image` | Sensors |
| `/wheel_odom`, `/joint_states` | What the wheels did |
| `/motor_status/gpio_states` | Current, supply voltage, temperature and last command of both motor controllers |
| `/status_light` | Colour of the lamp |

### Why Gazebo Harmonic

- **Looks:** its renderer draws shadows, textures and metal well enough for camera images
  that a person can judge.
- **Hardware:** it also runs without a graphics card, so the example works on a normal laptop
  and on a CI machine. Isaac Sim needs an RTX card.
- **License:** Apache 2.0, like this repository. It is also the Gazebo release that belongs
  to ROS 2 Jazzy.

## Change the field

The rows, the slope and the rough part are numbers at the top of `assets/field.py`. The image
build makes the ground and the grass from them. The other models are in `assets/meshes`, made
with Blender 5.3; `assets/models.py` builds them again after a change of the panels or rows. A
new row also needs its sign from there.

## Test

```bash
tests/run_e2e.sh
```

It starts the example without a window in its own Compose project, drives up row 17, then
backwards to the slope, and compares the drive with the exact position from the simulator. It
also checks that the robot stays in its place when it is parked on the slope, the speed of the
simulation and the rate of the sensors.

## Credits

The ground textures `sparse_grass`, `gravel_floor_02` and `dirt_aerial_03` are from
[Poly Haven](https://polyhaven.com), CC0, scaled down.
