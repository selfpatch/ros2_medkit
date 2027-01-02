# Offline mission example

A simulated solar farm in Gazebo and an inspection robot with ROS 2 Jazzy. The robot drives
along the rows with Nav2, up a slope and over rough ground, and takes 12 images of the panels
in row 17 to find the dirty ones.

![The robot on the path beside row 17, behind it the depot with two charging stations](docs/field.jpg)

This is a part of the example: the field, the robot and its mission. Faults on purpose, the
missions without a network and ros2_medkit follow, see
[#1041](https://github.com/selfpatch/ros2_medkit/issues/1041) to
[#1045](https://github.com/selfpatch/ros2_medkit/issues/1045).

## Run it

You need Linux, Docker with Compose, and about 6 GB of free disk space. No graphics card.

```bash
cd examples/offline_mission
docker compose up --build        # the field and the robot, without a window
```

Wait for the green lamp, or for `Managed nodes are active` in the output. Then start a mission in
a second terminal:

```bash
docker compose exec robot /entrypoint.sh ros2 action send_goal --feedback \
  /mission_controller/start_mission offmission_interfaces/action/StartMission "{route: short}"
```

With a window that follows the robot (X11 or XWayland), start it with `./window.sh --build`
instead. `docker compose --profile window down` stops everything.

The lamp on the mast is green when the robot is ready or on its mission, yellow when it is not
ready, and red after an aborted mission.

### Detail

The default is `DETAIL=low`: flat colours, no shadows, no grass, and a smaller picture of the
front camera and the inspection camera. The physics, the robot and the LiDAR are the same. The picture above has
`DETAIL=high`, which needs a graphics card.
With an NVIDIA card, `nvidia.sh` gives it to the containers, also without the NVIDIA
container runtime:

```bash
./nvidia.sh                      # writes compose.nvidia.yaml, again after a driver update
export COMPOSE_FILE=compose.yaml:compose.nvidia.yaml
./window.sh --build
```

The simulation has to run at real speed, because the length of a recording depends on the
clock of the computer. Measured for a minute during the mission in row 17, on a laptop with 16
threads and an RTX 3060:

| Drawn by | Detail | Window | Simulation speed | LiDAR scans per second |
|---|---|---|---|---|
| CPU | low | no | 1.00 | 10.0 |
| CPU, limited to 4 threads | low | no | 0.97 | 9.7 |
| CPU | high | no | 0.57, the mission was aborted | 5.7 |
| NVIDIA | high | yes | 1.00 | 10.0 |

With 4 threads there is nothing to spare: the mission works, but the test failed because the rate of
the LiDAR fell to 8.0 for a moment.

## The mission

| Route | What the robot does |
|---|---|
| `short` | Rows 17, 16 and 18, then back into the dock. About 9 minutes |
| `long` | The same rows twice |
| `home` | Only back to the dock, for example after a cancel |

The images are taken in the first pass of row 17. The result of the action has the number of
images, the rows that are missing and the reason when the mission was aborted:

| Reason | Meaning |
|---|---|
| `NO_IMAGES` | No image from the inspection camera for 2 s, or not all 12 images in row 17 |
| `NO_PROGRESS` | Less than 0.1 m and 0.2 rad in 3 s although the robot should drive or turn |
| `NAVIGATION` | No position, Nav2 cannot follow the path, or Nav2 is not running any more |

A crash in Nav2 is noticed after about 15 s, until then the robot can drive on.

After an abort the robot drives back to the depot, if it can, and the action ends as aborted. A
cancel stops the robot where it is.

A mission is refused while another one runs, while the robot is not ready, and when it is not at
the depot. The reason is in the output of the robot.

`drive_row` drives without a mission. Only one of them can run at a time:

```bash
docker compose exec robot /entrypoint.sh ros2 run offmission_robot drive_row           # up row 17
docker compose exec robot /entrypoint.sh ros2 run offmission_robot drive_row --to -2   # and back
```

It uses the lamp as well, green while it drives. After that the lamp shows again if a mission can
start.

## The camera on its own cable

The inspection camera is a device with its own network cable, like an industrial camera. It gets
the pictures from Gazebo and sends them as UDP packets over a virtual cable (`cam0` on the
robot). The driver puts the packets together and asks again for lost ones. This way the images
can fail like on a real robot:

```bash
docker compose exec robot ip link set cam0 down     # unplug, "up" plugs it in again
docker compose exec robot /entrypoint.sh gz topic -t /robot/camera_loss -m gz.msgs.Double -p 'data: 5'   # lose 5 %
```

The container of the robot needs `NET_ADMIN` and `SYS_ADMIN` to lay this cable. A Docker network
would not do, a container does not notice when it is unplugged there.

## What is in it

| Folder | Content |
|---|---|
| `assets/` | The layout of the field (`field.py`), the models and the scripts that make them |
| `sim/` | Writes the Gazebo world and starts the simulator and its window |
| `src/offmission_camera` | The inspection camera with its cable, and its ROS 2 driver |
| `src/offmission_drive` | ros2_control hardware component: one motor controller for each side |
| `src/offmission_interfaces` | Messages of the mission, the inspection and the camera |
| `src/offmission_robot` | Robot description, controllers, navigation, inspection, mission, `drive_row` |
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
| `/mission_controller/state` | Phase, row and images of the mission |
| `/inspection/status`, `/inspection/result` | Age of the images and rate of the scans, dirt in each image |
| `/inspection_camera/image`, `/inspection_camera/status` | Images from the driver, and its counters |
| `/camera_pan` | Requested angle of the inspection camera. It is not in TF |
| `/odometry/global` | Position on the map, from the wheels, the IMU and GNSS |

### Why Gazebo Harmonic

- **Looks:** its renderer draws shadows, textures and metal well enough for camera images
  that a person can judge.
- **Hardware:** it also runs without a graphics card, so the example works on a normal laptop
  and on a CI machine. Isaac Sim needs an RTX card.
- **License:** Apache 2.0, like this repository. It is also the Gazebo release that belongs
  to ROS 2 Jazzy.

## Change the field

The rows, the slope and the rough part are numbers at the top of `assets/field.py`. The image
build makes the ground, the grass and the map for Nav2 from them. The order of the rows, where the
robot turns and which panels it looks at are at the top of `assets/farm_map.py`. The other models
are in `assets/meshes`, made with Blender 5.3; `assets/models.py` builds them again after a change
of the panels or rows. A new row also needs its sign from there.

## Test

```bash
tests/run_e2e.sh
```

It starts the example without a window in its own Compose project. It takes about 15
minutes. `tests/run_e2e.sh mission` and `tests/run_e2e.sh drive` run only one part. Do not run
them at the same time on one computer, the simulation has to run at real speed.

`mission`:

1. A mission on the short route, with 5 % packet loss for the first half of row 17. All 12 images
   have to arrive, and the inspection has to find the dirty panels.
2. 20 times in a row, a new mission at the moment in which the last one ends. The same after a
   mission that was aborted.

`drive`:

1. A drive up row 17 and backwards to the slope, where the parked robot has to stay in its place.
2. A mission from there is refused. The way home is canceled, and once the motors do not answer:
   it has to end as aborted with `NO_PROGRESS`. Then the robot drives home.
3. A mission in which the camera is unplugged. It has to end as aborted with `NO_IMAGES`, and the
   robot has to come back.
4. A mission in which a part of Nav2 crashes. It has to end as aborted with `NAVIGATION`.

The drive is compared with the exact position from the simulator. The test also checks the speed
of the simulation and the rate of the sensors.

## Credits

The ground textures `sparse_grass`, `gravel_floor_02` and `dirt_aerial_03` are from
[Poly Haven](https://polyhaven.com), CC0, scaled down.
