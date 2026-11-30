# Husarion UGV in Gazebo

A Husarion Panther or Lynx driving in Husarion's headless Gazebo simulation, read by Medkit
with the [Husarion plugin](../../src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/README.md).
The fault manager records an MCAP bag of each confirmed fault outside the recapture cooldown.
`inject.sh` raises the driver and platform faults of the plugin's catalogue. The selfpatch agent can connect the robot to selfpatch Platform
(app.selfpatch.ai).

```bash
docker compose -f examples/husarion_ugv/compose.yaml up -d --build
curl -s localhost:8080/api/v1/components/panther_front_driver/faults
examples/husarion_ugv/inject.sh '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
examples/husarion_ugv/inject.sh '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
docker compose -f examples/husarion_ugv/compose.yaml down
```

## Requirements

- Linux with Docker and Docker Compose. The example and its test use GNU `date`, bash 4 and
  `timeout`.
- `jq` for `inject.sh` and `curl` for the commands above.
- The Gazebo image exists for linux/amd64 only, and compose pins the service to it. On an ARM
  host it runs under emulation and is slow.

The first `up --build` builds the gateway, the fault manager and the plugin from this tree
(`ros2-medkit-husarion-ugv-base`, the plugin's integration-test image), then the Medkit image of
this example on top of it.

## What runs

| Service | Content |
|---|---|
| `gazebo` | `husarion/husarion-ugv-gazebo:jazzy-2.3.2-20260622` (Jazzy only), headless |
| `medkit` | the fault manager, the gateway with the Husarion plugin, the virtual UGV, Husarion's system monitor |
| `agent` | the selfpatch agent, idle until it is paired, see [selfpatch Platform](#selfpatch-platform) |

All containers use `rmw_cyclonedds_cpp` and share `ROS_DOMAIN_ID`.

Husarion's Gazebo setup replaces the hardware interface with an e-stop system and has no battery
driver or system monitor, so the plugin does not get every topic it reads from Gazebo. The
Medkit container fills the gap:

| Topic | Source |
|---|---|
| `hardware/e_stop` | Gazebo (`husarion_ugv_gazebo/EStopSystem`); on at start, with the `hardware/e_stop_reset` and `hardware/e_stop_trigger` services |
| `battery/battery_status` | Gazebo's battery plugin through `ros_gz_bridge`; data only, the bridge sets the health to unknown |
| `system_status` | Husarion's system monitor (`husarion_ugv_diagnostics` 2.3.2): the CPU, RAM and disk of the machine that runs the container |
| `hardware/robot_driver_state`, `hardware/io_state`, `battery/charging_status` | the virtual UGV (`test/sim/virtual_ugv.py` of the plugin), which takes fault patches |

The robot drives on `<namespace>/cmd_vel` only after the e-stop reset, an operation of the Gazebo
control node (`e_stop_reset`; `e_stop_trigger` puts the e-stop on again). The gateway lists it
among the operations of the app of that node, `GET /api/v1/apps/<app>/operations`.

## Settings

Environment variables of `docker compose`, or a `.env` file next to the compose file.

| Variable | Default | Meaning |
|---|---|---|
| `ROBOT_MODEL_NAME` | `panther` | `panther` or `lynx` (driver `default`) |
| `ROBOT_NAMESPACE` | the model name | namespace of the robot's topics, empty for none; the plugin's robot id follows it |
| `ROS_DOMAIN_ID` | `0` | |
| `HUSARION_SIM_PORT` | `8080` | gateway port on the host's 127.0.0.1 |
| `HUSARION_SIM_SUBNET` | `172.16.232.0/24` | subnet of the compose network |
| `HUSARION_SIM_AGENT` | `1` | `0` starts no agent |
| `HUSARION_SIM_USE_SIM_TIME` | `1` | the virtual UGV and the system monitor stamp on Gazebo's `/clock` |
| `HUSARION_SIM_RECORD` | `1` | `0` turns recording off |
| `HUSARION_SIM_BAG_BEFORE` | `10` | seconds recorded before the fault; a decimal number above 0 with up to 6 decimals |
| `HUSARION_SIM_BAG_AFTER` | `10` | seconds recorded after the fault; a decimal number from 0 to 60 with up to 6 decimals, any other value, and a value outside the range of the other two, stops the container at start with an error |
| `HUSARION_SIM_BAG_MAX_PER_FAULT` | `3` | bags kept per fault code, `0` is unlimited; the oldest goes first |
| `HUSARION_SIM_BAG_COOLDOWN` | `10` | seconds before the same fault is recorded again; a decimal number of 0 or more with up to 6 decimals |

The gateway and the fault manager stay on the system clock: fault times, recording windows and
HTTP times are wall times. The lights frames come from Gazebo's own lights node and carry the
system clock.

## Faults

`inject.sh` hands a JSON merge patch to the virtual UGV and exits 1 with the reason when the
publisher refused it (a number in place of a driver, a misspelt field); the publisher keeps
publishing. The patch keys are listed in the
[design page](../../src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/design/index.rst) of the
plugin (section "Virtual UGV"), the fault codes in its section "What it reports". For example:

```bash
examples/husarion_ugv/inject.sh '{"drivers": {"front": {"can_error": true}}}'
examples/husarion_ugv/inject.sh '{"platform": {"write_pdo_cmds_error": true}}'
```

On a Lynx the driver is `default`. The fault manager runs with healing on, so a fault heals
when its flag falls.

What a patch can raise here depends on who publishes the topic. The virtual UGV publishes only
`hardware/robot_driver_state` and `hardware/io_state` (and `battery/charging_status`, which has
no fault). So `inject.sh` raises:

- every motor driver code (`<DRIVER>_DRIVER_*`) with a severity above none, from the
  `fault_flag`, `script_flag`, `runtime_error` and `driver` flags;
- the platform codes `PLATFORM_WRITE_PDO_CMDS_ERROR`, `PLATFORM_READ_PDO_MOTOR_STATES_ERROR`
  and `PLATFORM_READ_PDO_DRIVER_STATE_ERROR`;
- `PLATFORM_DRIVER_STATE_STALE`, with `{"publish": {"driver_state": false}}`, and
  `<DRIVER>_DRIVER_STATE_MISSING`, by removing a driver, for example `{"drivers": {"rear": null}}`
  on a Panther.

The battery comes from Gazebo's battery plugin, and the virtual UGV does not publish it here
(`publish.battery` is off). `{"publish": {"battery": true}}` makes the virtual UGV publish on the
same topic as Gazebo: a battery fault from a patch (`BATTERY_*`) then appears, and the battery
values alternate between the two publishers. `BATTERY_STATE_STALE` cannot be raised while Gazebo
publishes. `COMPUTER_STATUS_STALE` cannot be raised by a patch either: `system_status` comes from
Husarion's system monitor. That one is raised by stopping the monitor process without ending it, and
healed by resuming it:

```bash
docker compose -f examples/husarion_ugv/compose.yaml exec medkit pkill -STOP -f 'lib/husarion_ugv_diagnostics/system_monitor'
docker compose -f examples/husarion_ugv/compose.yaml exec medkit pkill -CONT -f 'lib/husarion_ugv_diagnostics/system_monitor'
```

## Recordings

The fault manager writes an MCAP bag of the window around a confirmed fault. Not every confirmed
fault gets its own bag: a fault that returns within the cooldown is not recorded again, a fault
code keeps at most `HUSARION_SIM_BAG_MAX_PER_FAULT` bags, and a fault that confirms while a
recording is open shares its bag (at most 32 faults attach to one recording). The faulting
components are plugin components, not ROS nodes, so the bag holds every topic on the graph
except the sensor topics: the topics the plugin reads and the robot's motion (`odometry/*`,
`cmd_vel`, `joint_states`, `imu/data`). `io_state` and `e_stop` are published on change, so a
bag holds them only when they changed inside its window. The bags are served under the
component that reported the fault:

```bash
curl -s localhost:8080/api/v1/components/panther_front_driver/bulk-data/rosbags | jq '.items[].id'
curl -sO localhost:8080/api/v1/components/panther_front_driver/bulk-data/rosbags/<id>
```

The download is the `.mcap` file; Foxglove and Lichtblick open it.

## Restarts

The Medkit container behaves like a robot across restarts. The fault manager keeps the faults
(healed ones too) and the recording index in sqlite, and the database and the bags are in the
volume `medkit-state`. After `restart`, or `stop` and `up -d`, the faults and recordings are
still served. A stop lets an open recording finish its post-fault window, so it can take up to
the window plus a few seconds (`stop_grace_period` is 90 s, above the longest window); the
virtual UGV and the system monitor keep publishing meanwhile. A recording that could not be
written, or that the fault manager discarded, does not hold a stop. When any process of the
container ends by itself, the container stops the others the same way and exits with the status
of the one that ended (1 when that was 0); its log says which one. `down -v` removes the volume
and starts clean.

## Network exposure

The gateway listens on all interfaces of the `medkit` container with
`server.allow_unauthenticated_remote: true` (set in `entry.sh`). The agent runs in its own
container and reaches the gateway over the compose network; without that setting the gateway
refuses to start on a non-loopback address without authentication. Compose publishes the port on
the host's 127.0.0.1 only, so the gateway is not reachable from other machines. Anything else
on the compose network can control the simulated robot without a login.

## selfpatch Platform

The `agent` service starts with a plain `docker compose up` and is on by default. Until it is
paired it is idle: it opens no network connection, and its log says how to pair and how to turn
it off.

To connect the robot, in the platform open Fleet > Add robot > "Through the selfpatch agent",
copy the pairing code and run:

```bash
docker compose -f examples/husarion_ugv/compose.yaml run --rm agent pair --medkit-url http://medkit:8080
```

The running agent starts by itself once the pairing is stored. `--platform-url <address>`
pairs with a platform other than app.selfpatch.ai. The pairing is kept in the volume
`agent-state`; `down -v` removes it.

To turn the agent off, set `HUSARION_SIM_AGENT=0`:

```bash
HUSARION_SIM_AGENT=0 docker compose -f examples/husarion_ugv/compose.yaml up -d
```

Then no agent container runs and nothing connects to the platform. The agent image is
`ghcr.io/selfpatch/agent:0.5.0`; `agent/` wraps it in a small image with a start script,
because the agent image has no shell and `agent run` on an unpaired device exits at once.

## Test

`run_e2e.sh` runs the whole example as its own compose project (`husarion-sim-e2e`, gateway on
127.0.0.1:18080), so a running `husarion-sim` and its agent stay as they are:

```bash
examples/husarion_ugv/run_e2e.sh
ROBOT_MODEL_NAME=lynx examples/husarion_ugv/run_e2e.sh
ROBOT_NAMESPACE= examples/husarion_ugv/run_e2e.sh
```

It checks Gazebo's battery and e-stop in Medkit (a patch of the virtual UGV leaves the e-stop
alone), one CPU entry per CPU from the real system monitor, no motion while the e-stop is on
and motion after the reset through Medkit, no stale driver fault (also when Gazebo's clock
arrives late), an injected fault that confirms and heals, its recording (MCAP, under the
faulting component, with the fault inside its time span), a second recording for the second
occurrence, every stamped topic within 10 s of `/clock`, every topic decoded, the recordings and
the fault history after a restart and after `stop` and `up -d`, recordings cut by a stop inside
whole, fractional and long post-fault windows, the refused window, the cooldown, the cap of
recordings per fault, the stop handling of the container, and the agent: running after a plain
`up`, no connection and no agent process while unpaired, none at all with
`HUSARION_SIM_AGENT=0`. The pairing and the connection to a platform are not part of the test.
`E2E_SKIP=main,extra,state` leaves out the stages between the start and the agent. The run ends with a
line that says `0 failed`. `KEEP=1` leaves what the run started.
