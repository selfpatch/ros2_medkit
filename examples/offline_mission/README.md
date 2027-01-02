# Offline mission example

A simulated solar farm in Gazebo and an inspection robot with ROS 2 Jazzy. The robot drives
along the rows with Nav2, up a slope and over rough ground, and takes 12 images of the panels
in row 17 to find the dirty ones. It has no network in the field. ros2_medkit runs on the robot: it
says if the robot is ready, starts the mission and keeps the faults with their recordings until the
robot is back.

![The robot on the path beside row 17, behind it the depot with two charging stations](docs/field.jpg)

This is a part of the example. More faults on purpose and the guides for them follow, see
[#1043](https://github.com/selfpatch/ros2_medkit/issues/1043) to
[#1045](https://github.com/selfpatch/ros2_medkit/issues/1045).

## Run it

You need Linux, Docker with Compose, and about 8 GB of free disk space. No graphics card.
The first build takes about 25 minutes, because it compiles the gateway and the fault manager of this
repository.

```bash
cd examples/offline_mission
docker compose up --build        # the field and the robot, without a window
```

Wait for the green lamp, or for `Managed nodes are active` in the output. Then start a mission in
a second terminal:

```bash
curl -X POST http://localhost:8080/api/v1/apps/commands/operations/start_mission/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"route": "short"}}'
```

It checks the robot first and says what is wrong when the robot is not ready. The guide
[Is the robot ready?](docs/ready.md) goes through the check and the start step by step.

A few seconds later the REST API does not answer any more, because the robot has left its network. It
answers again when the robot is back in its dock, see [No network in the field](#no-network-in-the-field).

With a window that follows the robot (X11 or XWayland), start it with `./window.sh --build`
instead. `docker compose --profile '*' down` stops everything. The faults and recordings stay in
a volume, `down --volumes` deletes them.

The port is published on this computer only, because the example has no login. `export MEDKIT_PORT=8081`
changes it.

The lamp on the mast is green when the robot can drive or is on its mission, yellow when it cannot, and
red after an aborted mission until the next one. It does not know about open faults, LiDAR scans or disk space.
Only the check says if the robot is ready.

### Detail

The default is `DETAIL=low`: flat colours, no shadows, no grass, and a smaller picture of the
front camera and the inspection camera. The front camera takes one picture per second instead of five, because no
program needs it. The physics, the robot and the LiDAR are the same. The picture above has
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
| CPU, limited to 4 threads | low | no | 0.90 | 9.0 |
| CPU | high | no | 0.57, the mission was aborted | 5.7 |
| NVIDIA | high | yes | 1.00 | 10.0 |

The rows with low detail are with Medkit on the robot, the others were measured before it was
added. With 4 threads there is nothing to spare: the mission works, but the test fails, because the
simulation is too slow and the rate of the LiDAR fell to 3.5 for a moment.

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

After an abort the robot drives back to the depot, if it can, and the action ends as aborted. The app
`mission_controller` reports the fault `MISSION_ABORTED` at once, with the row, the reason and the number of
images. It stays open until somebody clears it, and until then `commands/start_mission` refuses the next one. The
guide [Why did it stop?](docs/stopped.md) goes from this fault to the part that is broken. A
cancel stops the robot where it is, and is not a fault.

A mission is refused while another one runs, while the robot is not ready, and when it is not at
the depot. The reason is in the output of the robot, and in the REST API in the log of the app
`mission_controller`.

`drive_row` drives without a mission. Only one of them can run at a time:

```bash
docker compose exec robot /entrypoint.sh ros2 run offmission_robot drive_row           # up row 17
docker compose exec robot /entrypoint.sh ros2 run offmission_robot drive_row --to -2   # and back
```

It uses the lamp as well, green while it drives. After that the lamp shows again if a mission can
start.

## No network in the field

The robot has a network only at the depot. It is lost 1.2 m from the dock, always at the same place
of the route, and comes back when the robot is in its dock. The mission does not need it, and Medkit goes on
with its work on the robot: a fault in the field gets its time and its recording there.

Try it during a mission. `docker compose exec` still works in the field, like a cable to the robot:

```bash
API=http://localhost:8080/api/v1
curl -m 3 $API/health                                         # no answer, a timeout after 3 s
docker compose exec -T robot curl -s http://localhost:8080/api/v1/health | jq .status   # "healthy"
docker compose exec robot /entrypoint.sh ros2 service call /fault_manager/report_fault \
  ros2_medkit_msgs/srv/ReportFault \
  "{fault_code: FIELD_TEST, event_type: 0, severity: 2, description: only a test, source_id: /inspection}"
```

When the robot is back, the fault is there with the time at which it happened, and its recording can
be downloaded:

```bash
curl -s $API/apps/inspection/faults | jq '.items[] | {fault_code, at: (.first_occurred | todate)}'
ID=$(curl -s $API/apps/inspection/bulk-data/rosbags | jq -r '.items[0].id')
curl -s -O -J $API/apps/inspection/bulk-data/rosbags/$ID
curl -s -X DELETE $API/apps/inspection/faults/FIELD_TEST      # the robot is not ready with an open fault
```

A robot that was stopped in the field stays without a network. Send it home from its own computer:

```bash
docker compose exec robot /entrypoint.sh ros2 service call /commands/start_mission \
  offmission_interfaces/srv/StartRoute "{route: home}"
```

To keep the network everywhere, run `export NETWORK=everywhere` before you start the example. Stay in this
terminal: a later `docker compose up` or `run` without this setting starts the robot again with the default.
The same is true for `RECORDING` and `MEDKIT_PORT`.

The program `uplink` in the container of the robot knows from Gazebo where the robot is, and drops all
packets on its network with the outside. They are dropped and not refused, so a client waits until its
timeout, as with a real robot. The signals of the simulated devices have their own Docker network,
`wiring`, and go on. If `uplink` cannot do its work, the robot stops with a message. The robot also needs the
simulator to start: after `the simulator is not running`, start both again.

## A loose camera cable

The app `simulator` breaks a part of the robot. It is not a part of the robot, and the robot never gets to
know the name of the fault. Loosen the cable of the inspection camera and start a mission:

```bash
API=http://localhost:8080/api/v1
curl -s -X POST $API/apps/simulator/operations/start_fault/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"fault": "camera-cable-loose"}}'
curl -s -X POST $API/apps/commands/operations/start_mission/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"route": "short"}}'
```

On the rough part of row 17 the plug loses contact, and the cable has no link any more. The inspection
reports the fault `NO_IMAGES`, the mission is given up with the fault `MISSION_ABORTED`, and the robot drives home.
After about three minutes it is back. At the depot the plug sits still and the images are back, so `NO_IMAGES` is
over. That is why you ask for all faults after a mission, also for those that are over:

```bash
curl -s "$API/faults?status=all" | jq '.items[] | {fault_code, status, at: (.last_occurred | todate)}'
curl -s $API/apps/inspection/faults/NO_IMAGES | jq '.environment_data.snapshots[]
  | select(."x-medkit".topic == "/inspection_camera/status") | .data'      # connected: false
```

The fault says only that there were no images. The state of the camera driver at that moment says why:
`connected` is false, so it is the cable. The recording of the fault shows the same. The guide
[Why did it stop?](docs/stopped.md) does this step by step.

The robot is ready again when `MISSION_ABORTED` is cleared. But the cable stays loose, and each mission ends like
this until the reset:

| Operation of `simulator` | What it does |
|---|---|
| `start_fault` | Breaks a part. With `"when": "now"` it starts at once, and at the depot it is over after 15 s |
| `show_fault` | Says what is broken, and since when |
| `reset_robot` | Repairs everything, stops the mission, puts the robot into its dock and clears the open faults. Old faults and recordings stay |

The lamp keeps the colour of the last mission after a reset. In the field the REST API has no network, so
start the reset there with `docker compose exec robot curl`.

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

## Medkit on the robot

The gateway and the fault manager of ros2_medkit run beside the software of the robot, built from
this repository. `config/manifest.yaml` of `offmission_robot` names the parts of the robot, its
apps and its functions:

```bash
curl -s http://localhost:8080/api/v1/apps | jq -r '.items[].id'
curl -s http://localhost:8080/api/v1/apps/inspection/data/%2Finspection%2Fstatus | jq .data
```

A fault gets a recording of all topics, from 10 s before it until 10 s after it. Left out are the
images, the clock, the log messages and the inside of ros2_control. A fault during
a recording becomes a part of it, and right after one there is less time before the fault.

The inspection reports `NO_IMAGES` when no image arrived for 2 s, and says that it is over when images
arrive again. Before the first image of the camera there is no fault, only the check says that the images are
missing. The mission controller reports `MISSION_ABORTED`, for each reason of an abort. No node says that this one
is over.

### selfpatch Platform

An agent can connect the robot to selfpatch Platform (app.selfpatch.ai). It is off by default. In
the platform open Fleet > Add robot > "Through the selfpatch agent", copy the pairing code and run:

```bash
docker compose run --rm agent pair --medkit-url http://localhost:8080
docker compose --profile platform up --detach agent
```

The agent runs on the robot, so the platform does not reach the robot in the field either. The pairing
is kept in the volume `agent-data`. When a command recreates only the robot, run the second command
again with the same settings, because the agent is still in the network of the old container. The
platform can start the services of the robot, so the check is there as `preflight` of the app
`commands`, and the mission as `start_mission` and `stop_mission`.

## What is in it

| Folder | Content |
|---|---|
| `assets/` | The layout of the field (`field.py`), the models and the scripts that make them |
| `sim/` | Writes the Gazebo world and starts the simulator and its window |
| `src/offmission_camera` | The inspection camera with its cable, and its ROS 2 driver |
| `src/offmission_drive` | ros2_control hardware component: one motor controller for each side |
| `src/offmission_interfaces` | Messages of the mission, the inspection and the camera |
| `src/offmission_robot` | Robot description, controllers, navigation, inspection, mission, preflight, Medkit config, `drive_row` |
| `src/offmission_sim` | Gazebo side: grip of the tyres, watchdog of the drive, status light, network loss, the app `simulator` |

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
| `/commands/preflight`, `/commands/start_mission`, `/commands/stop_mission` | Services: the check before a mission, its start and its stop |
| `/simulator/start_fault`, `/simulator/show_fault`, `/simulator/reset_robot` | Services: break a part, show what is broken, start again |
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

It starts the example without a window in its own Compose project. It takes about 25
minutes. `tests/run_e2e.sh ready`, `offline`, `fault`, `mission` and `drive` run only one part. Do not run
them at the same time on one computer, the simulation has to run at real speed. CI runs each part on a
computer of its own after a change of the example.

`ready`, the requests of the guide [Is the robot ready?](docs/ready.md):

1. Without its recorder the robot is not ready, and `start_mission` refuses.
2. Not ready with too little disk space, with half of the LiDAR scans, with an open fault, and while the
   fault manager hangs. Ready again after each of them.
3. A recording of a fault has the time before and after it.
4. A mission that is started, followed and stopped with the REST API, and a wrong request.

`offline`, seen from outside of the robot, so it needs `python3` on your computer:

1. The REST API gives no answer while the robot is in the field, and answers again when it is back.
2. The camera is unplugged in the field, so the mission fails there. At the depot the fault
   `MISSION_ABORTED` has the reason and its real time. Its recording was finished in the field and can be
   downloaded.

`python3 tests/check_offline.py --stay 360` does this on an example that already runs, and lets the robot stand
in the field for 6 minutes after its failed mission.

`fault`, with the app `simulator`:

1. With a loose cable the robot is ready and starts. The cable loses its link on the rough part of row 17.
   `NO_IMAGES` has to be reported and recorded, the robot has to come back without a link, and the fault has
   to be over at the depot.
2. The requests of the guide [Why did it stop?](docs/stopped.md): the robot is not ready until `MISSION_ABORTED` is
   cleared, and the recording shows the cable first and then the abort.
3. After a reset the robot passes the same place and takes all images on the way. A second reset puts it back
   into its dock from the middle of this mission, and clears a fault that is open.
4. The same fault at the depot: the robot is not ready until the plug has contact again. When it
   happens again, the fault gets a new recording. Wrong requests.

`mission`:

1. A mission on the short route, without a network in the field and with 5 % packet loss from the
   camera for the first half of row 17. All 12 images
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
5. After each of these aborts, the fault `MISSION_ABORTED` has the place and the reason.

The drive is compared with the exact position from the simulator. The test also checks the speed
of the simulation and the rate of the sensors.

## Credits

The ground textures `sparse_grass`, `gravel_floor_02` and `dirt_aerial_03` are from
[Poly Haven](https://polyhaven.com), CC0, scaled down.
