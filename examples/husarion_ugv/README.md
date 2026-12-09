# Husarion UGV in Gazebo

A Husarion Panther or Lynx driving in Husarion's headless Gazebo simulation, read by Medkit
with the [Husarion plugin](../../src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/README.md).
The fault manager records an MCAP bag of each confirmed fault outside the recapture cooldown.
`inject.sh` raises the driver and platform faults of the plugin's catalogue. The selfpatch agent can connect the robot to selfpatch Platform
(app.selfpatch.ai).

```bash
docker compose -f examples/husarion_ugv/compose.yaml up -d --build
until curl -sf localhost:8080/api/v1/components/panther_front_driver >/dev/null; do sleep 2; done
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
| `gazebo` | `husarion/husarion-ugv-gazebo:jazzy-2.3.2-20260622` (Jazzy only), headless, built on top of it without the bridge of the battery state (`gazebo/Dockerfile`) |
| `medkit` | the fault manager, the gateway with the Husarion plugin, the virtual UGV, Husarion's system monitor |
| `agent` | the selfpatch agent, idle until it is paired, see [selfpatch Platform](#selfpatch-platform) |

All containers use `rmw_cyclonedds_cpp` and share `ROS_DOMAIN_ID`.

Husarion's Gazebo setup replaces the hardware interface with an e-stop system and has no battery
driver or system monitor, so the plugin does not get every topic it reads from Gazebo. The
Medkit container fills the gap:

| Topic | Source |
|---|---|
| `hardware/e_stop` | Gazebo (`husarion_ugv_gazebo/EStopSystem`); on at start, with the `hardware/e_stop_reset` and `hardware/e_stop_trigger` services |
| `battery/battery_status` | the virtual UGV: percentage 0.75 and health GOOD at start, patched with `inject.sh`; Gazebo's bridge for this topic is removed, so it is the only publisher |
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
| `HUSARION_SIM_BAG_BEFORE` | `10` | seconds recorded before the fault; a decimal number above 0 and up to 3600 with up to 6 decimals |
| `HUSARION_SIM_BAG_AFTER` | `10` | seconds recorded after the fault; a decimal number from 0 to 60 with up to 6 decimals, any other value, and a value outside the range of the other two, stops the container at start with an error; the check runs only with `HUSARION_SIM_RECORD=1` |
| `HUSARION_SIM_BAG_MAX_PER_FAULT` | `3` | bags kept per fault code, a whole number from 0 to 999999 (digits only), `0` is unlimited; the oldest goes first; any other value stops the container at start with an error; the check runs only with `HUSARION_SIM_RECORD=1` |
| `HUSARION_SIM_BAG_COOLDOWN` | `10` | seconds before the same fault is recorded again; a decimal number from 0 to 3600 with up to 6 decimals |
| `HUSARION_SIM_GATEWAY_STOP_S` | `10` | whole seconds from 1 to 10 the stop waits for the gateway to exit before it kills it; any other value stops the container at start with an error |
| `HUSARION_SIM_CLOCK_WAIT_S` | `180` | whole seconds from 1 to 3600 the start waits for Gazebo's `/clock`; when none arrives the container exits 1 and says so; any other value stops the container at start with an error |

The gateway and the fault manager stay on the system clock: fault times, recording windows and
HTTP times are wall times. The lights frames come from Gazebo's own lights node and carry the
system clock.

## Faults

`inject.sh` hands a JSON merge patch to the virtual UGV. It exits 1 with the reason when the
publisher refused the patch (a number in place of a driver, a misspelt field; the publisher keeps
publishing) and when the patch names a driver the running model does not have, or a name that is
empty or has a space or a newline: `front` and `rear` on a Panther, `default` on a Lynx (the model of the running
container, whatever the caller's environment says). It waits for the virtual UGV, which starts after
the gateway. The virtual UGV follows Gazebo's clock, so it reads nothing while the simulation
stands still. After 10 s (`INJECT_WAIT_S`, whole seconds from 1 to 3600) `inject.sh` withdraws the patch and exits 1: it does not apply later. The
virtual UGV claims a patch by renaming it and `inject.sh` withdraws it by renaming it, so a patch is
either applied or withdrawn, and `inject.sh` says which: when the virtual UGV claimed the patch at the
end of the wait, `inject.sh` waits for the outcome and reports it (applied, refused, or exit 1 when the
virtual UGV does not finish). The patch keys are listed in the
[design page](../../src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/design/index.rst) of the
plugin (section "Virtual UGV"), the fault codes in its section "What it reports". For example:

```bash
examples/husarion_ugv/inject.sh '{"drivers": {"front": {"can_error": true}}}'
examples/husarion_ugv/inject.sh '{"platform": {"write_pdo_cmds_error": true}}'
```

On a Lynx the driver is `default`. The fault manager runs with healing on, so a fault heals
when its flag falls.

What a patch can raise here depends on who publishes the topic. The virtual UGV publishes
`hardware/robot_driver_state`, `hardware/io_state`, `battery/battery_status` and
`battery/charging_status` (which has no fault). So `inject.sh` raises:

- every motor driver code (`<DRIVER>_DRIVER_*`) with a severity above none, from the
  `fault_flag`, `script_flag`, `runtime_error` and `driver` flags;
- the platform codes `PLATFORM_WRITE_PDO_CMDS_ERROR`, `PLATFORM_READ_PDO_MOTOR_STATES_ERROR`
  and `PLATFORM_READ_PDO_DRIVER_STATE_ERROR`;
- `PLATFORM_DRIVER_STATE_STALE`, with `{"publish": {"driver_state": false}}`, and
  `<DRIVER>_DRIVER_STATE_MISSING`, by removing a driver, for example `{"drivers": {"rear": null}}`
  on a Panther.

- the battery codes: `BATTERY_<HEALTH>` (`OVERHEAT`, `DEAD`, `OVERVOLTAGE`, `UNSPEC_FAILURE`, `COLD`,
  `WATCHDOG_TIMER_EXPIRE`, `SAFETY_TIMER_EXPIRE`) with `{"battery": {"power_supply_health": <value>}}`
  (`sensor_msgs/BatteryState` health: GOOD 1, OVERHEAT 2, DEAD 3, OVERVOLTAGE 4, UNSPEC_FAILURE 5,
  COLD 6, WATCHDOG_TIMER_EXPIRE 7, SAFETY_TIMER_EXPIRE 8), and `BATTERY_STATE_STALE` with
  `{"publish": {"battery": false}}`. The other fields of `battery` are `voltage`, `current`,
  `temperature`, `charge`, `percentage` and `power_supply_status`. Health UNKNOWN (0) is no reading:
  the battery faults keep their state and are not reported until a known health arrives.

`COMPUTER_STATUS_STALE` cannot be raised by a patch: `system_status` comes from
Husarion's system monitor. That one is raised by stopping the monitor process without ending it, and
healed by resuming it:

```bash
docker compose -f examples/husarion_ugv/compose.yaml exec medkit pkill -STOP -f 'lib/husarion_ugv_diagnostics/system_monitor'
docker compose -f examples/husarion_ugv/compose.yaml exec medkit pkill -CONT -f 'lib/husarion_ugv_diagnostics/system_monitor'
```

## Battery fault

A battery fault, from the reading to the acknowledgement, through the gateway's API only. The
battery component is `<robot id>_battery` (`panther_battery` by default). The ids of the e-stop
operations are read from the stack:

```bash
G=localhost:8080/api/v1 B=panther_battery
op() { for a in $(curl -s $G/apps | jq -r '.items[].id'); do curl -s $G/apps/$a/operations | jq -r --arg a "$a" --arg s "$1" '.items[] | select(.name | endswith($s)) | "apps/\($a)/operations/\(.id)"'; done; }
status() { curl -s "$G/components/$B/faults?status=all" | jq -r '[.items[] | select(.fault_code == "BATTERY_OVERHEAT").status][0] // "absent"'; }
estop() { curl -s $G/components/panther/data/e_stop | jq .data; }
RESET=$(op e_stop_reset) TRIGGER=$(op e_stop_trigger)
curl -s -X POST -H 'Content-Type: application/json' -d '{}' $G/$RESET/executions
until [ "$(estop)" = false ]; do sleep 1; done
examples/husarion_ugv/inject.sh '{"battery": {"power_supply_health": 2}}'
until [ "$(status)" = CONFIRMED ]; do sleep 1; done
curl -s "$G/components/$B/faults" | jq '.items[] | {fault_code, status}'
until curl -s $G/components/$B/bulk-data/rosbags | jq -e '[.items[] | select(."x-medkit".fault_codes | index("BATTERY_OVERHEAT"))] | length > 0' >/dev/null; do sleep 1; done
curl -s $G/components/$B/bulk-data/rosbags | jq '.items[] | {id, codes: ."x-medkit".fault_codes}'
curl -s -X POST -H 'Content-Type: application/json' -d '{}' $G/$TRIGGER/executions
until [ "$(estop)" = true ]; do sleep 1; done
curl -s $G/components/panther/data/e_stop | jq .data
examples/husarion_ugv/inject.sh '{"battery": {"power_supply_health": 0}}'
until [ "$(curl -s $G/components/$B/data/power_supply_health | jq .data)" = 0 ]; do sleep 1; done
curl -s "$G/components/$B/faults" | jq '.items[] | {fault_code, status}'
examples/husarion_ugv/inject.sh '{"battery": {"power_supply_health": 1}}'
until [ "$(status)" = HEALED ]; do sleep 1; done
curl -s -X DELETE $G/components/$B/faults/BATTERY_OVERHEAT
curl -s -w '\n' -X POST -H 'Content-Type: application/json' -d '{}' $G/$RESET/executions
until [ "$(estop)" = false ]; do sleep 1; done
curl -s "$G/components/$B/faults" | jq '.items | length'
```

Health OVERHEAT confirms `BATTERY_OVERHEAT`, and the fault manager records a bag of it, listed
under the battery component. The e-stop trigger puts the e-stop on. Health UNKNOWN is no reading:
the fault stays `CONFIRMED`. Health GOOD heals it (the fault manager needs a few report intervals),
the `DELETE` acknowledges it and removes it from the list (the last request prints 0), and the
reset takes the e-stop off. The `until` lines wait for what the line before them started. The e2e
runs this block as written, on a fresh stack, and then every step again with its own checks
(`E2E_SKIP` token `battery`).

## Recordings

The fault manager writes an MCAP bag of the window around a confirmed fault. Not every confirmed
fault gets its own bag: a fault that returns within the cooldown is not recorded again, a fault
code keeps at most `HUSARION_SIM_BAG_MAX_PER_FAULT` bags, and a fault that confirms while a
recording is open shares its bag (at most 32 faults attach to one recording). The faulting
components are plugin components with no ROS node, so the bag holds every topic on the graph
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
written, or that the fault manager discarded, does not hold a stop. The stop exits 1 when the
recording that was open at the stop was not kept: it did not complete before the deadline,
storing it failed during the stop, or the fault manager died in it; a write error that happened
before the stop does not count. The stop is judged from the fault manager's log once more after the
fault manager has exited, so a recording that fails or does not end as the fault manager stops
exits 1 too. A start empties the control directory of the virtual UGV (`/tmp/ugv_ctl`), so a
patch that `inject.sh` left when the container went down is not applied after the restart. A start also
removes the fault manager's log and FIFOs of the run before, so a stop judges only the log of its own run.
When any process of the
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

It runs the quick start of this README from a cold start (Panther, default namespace only), checks the
virtual UGV's battery as the only publisher of the topic and Gazebo's e-stop in Medkit (a patch of
the virtual UGV leaves the e-stop alone), a battery fault through the API from the reading to the
acknowledgement, a patch that is refused for a driver the model does not have and a patch that is
withdrawn while the simulation stands still, one CPU entry per CPU from the real system monitor, no motion while the e-stop is on
and motion after the reset through Medkit, no stale driver fault (also when Gazebo's clock
arrives late), an injected fault that confirms and heals, its recording (MCAP, under the
faulting component, with the fault inside its time span), a second recording for the second
occurrence, every stamped topic within 10 s of `/clock`, every topic decoded, the recordings and
the fault history after a restart and after `stop` and `up -d`, recordings cut by a stop inside
whole, fractional and long post-fault windows, the refused window, the cooldown, the cap of
recordings per fault, the stop handling of the container, and the agent: running after a plain
`up`, no connection and no agent process while unpaired, none at all with
`HUSARION_SIM_AGENT=0`. The pairing and the connection to a platform are not part of the test.
`E2E_SKIP=main,inject,battery,extra,state` leaves out the stages between the start and the agent. The run ends with a
line that says `0 failed`. `KEEP=1` leaves what the run started.
