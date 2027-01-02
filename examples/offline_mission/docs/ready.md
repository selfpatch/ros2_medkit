# Is the robot ready?

The robot is alone in the field during its mission. Nobody sees a full disk there, and a fault
without a recording is hard to explain afterwards. So the robot is checked at the depot, before
it drives. This guide shows the check, three ways to make it fail, and the start of a mission.

In the field the robot has no network, so nobody can follow its mission from outside. For this guide
it keeps the network everywhere. Set this in the terminal in which you start the example, and in
the one for the commands of this guide:

```bash
export NETWORK=everywhere
```

Then start the example, see the [README](../README.md#run-it). You need `curl` and `jq`. All
requests go to the REST API of the robot:

```bash
API=http://localhost:8080/api/v1
```

## The check

`commands` is an app of the robot and `preflight` is one of its operations:

```bash
curl -s -X POST $API/apps/commands/operations/preflight/executions \
  -H 'Content-Type: application/json' -d '{}' | jq .parameters
```

```json
{
  "free_disk_mb": 15220,
  "problems": [],
  "ready": true,
  "scans_per_second": 10.0
}
```

In the first seconds after the start it is not ready: Nav2 is not running yet, and the programs
have to find each other. Each problem has a text and the `app` to look at, for example in `$API/apps/<app>/data` or
`$API/apps/<app>/logs`.

| What is checked | App in the problem |
|---|---|
| The robot knows its position | `ekf_map` |
| It is at the depot, and no mission is running | `mission_controller` |
| The inspection camera delivers images | `inspection_camera` |
| Nav2 is active | `bt_navigator` |
| At least 8 LiDAR scans per second, as the mean of 5 s | `inspection` |
| The fault manager answers, and its recorder is on | `fault_manager` |
| At least 500 MB of disk space are free, as much as all recordings can need | `fault_manager` |
| No fault with the severity `ERROR` or `CRITICAL` is open | the app that reported it |

## Too little disk space

Nobody has to fill a disk to see this. Ask for more space than there is, 100 TB:

```bash
curl -s -X PUT $API/apps/commands/configurations/min_free_disk_mb \
  -H 'Content-Type: application/json' -d '{"data": 100000000}' | jq .data
```

The check is not ready now:

```json
{
  "free_disk_mb": 15220,
  "problems": [
    {
      "app": "fault_manager",
      "text": "only 15220 MB of disk space are free, 100000000 MB are needed"
    }
  ],
  "ready": false,
  "scans_per_second": 10.0
}
```

Go back to the old limit:

```bash
curl -s -X DELETE $API/apps/commands/configurations/min_free_disk_mb
```

## Too few LiDAR scans

A computer that has too much to do gets less done per second. Let the simulation run at half
speed, then only 5 scans per second arrive:

```bash
docker compose exec robot /entrypoint.sh gz service -s /world/farm/set_physics \
  --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 5000 \
  --req 'max_step_size: 0.004, real_time_factor: 0.5'
```

After 5 s the check says `only 5.0 LiDAR scans per second, 8.0 are needed`. The same command with
`real_time_factor: 1.0` brings them back.

## The recorder is off

Start the robot again without its recorder. The simulation goes on:

```bash
RECORDING=false docker compose up --detach robot
```

When the robot has started, the check says
`the recorder is off, a fault in the field would have no recording`. Turn it on again with
`docker compose up --detach robot`.

## Start the mission

The mission is an action of the mission controller, and an operation in the REST API. The route
belongs into `parameters`:

```bash
curl -s -X POST $API/apps/mission_controller/operations/start_mission/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"route": "short"}}' | jq .
```

```json
{
  "id": "8c1f1e0b6c3f4f0f9a2d5b7e6d4c3b2a",
  "status": "running"
}
```

With this `id` you can see if the mission still runs, or stop it. The mission controller says what
the robot does:

```bash
ID=8c1f1e0b6c3f4f0f9a2d5b7e6d4c3b2a
MISSION=$API/apps/mission_controller/operations/start_mission/executions/$ID
curl -s $MISSION | jq .status
curl -s $API/apps/mission_controller/data/%2Fmission_controller%2Fstate | jq '.data | {phase, row, images_done}'
curl -s -X PUT $MISSION -H 'Content-Type: application/json' -d '{"capability": "stop"}'
```

A mission that was stopped leaves the robot where it is. The route `home` brings it back:

```bash
curl -s -X POST $API/apps/mission_controller/operations/start_mission/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"route": "home"}}' | jq .status
```

### A wrong request

Without `parameters` the gateway does not know that `route` belongs to the mission. The mission
controller gets an empty route and refuses it:

```bash
curl -s -X POST $API/apps/mission_controller/operations/start_mission/executions \
  -H 'Content-Type: application/json' -d '{"route": "short"}' | jq .message
```

```json
"Goal rejected"
```

An action of ROS 2 cannot say why it refuses a goal. The reason is in the log of the app:

```bash
curl -s $API/apps/mission_controller/logs | jq -r '.items[-1].message'
```

```text
mission refused: the route is one of short, long, home
```

### Check and start in one request

Wait until the robot is back at the depot, then the phase of the mission controller is `done`. The
action only looks at what the mission needs to drive. `commands/start_mission` runs the whole
check first and starts only when the robot is ready. It is a service, for clients that cannot
start an action:

```bash
curl -s -X POST $API/apps/commands/operations/start_mission/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"route": "short"}}' | jq .parameters
```

```json
{
  "message": "started, see the state of the mission controller",
  "success": true
}
```

The answer has no `id`. `commands/stop_mission` stops a mission without it, no matter who started it:

```bash
curl -s -X POST $API/apps/commands/operations/stop_mission/executions \
  -H 'Content-Type: application/json' -d '{}' | jq .parameters
```

```json
{
  "message": "the robot stops, the route home brings it back",
  "success": true
}
```

With a problem, the `success` of `start_mission` is `false` and the message starts with `not ready:`. The route `home`
skips the check, because the robot has to come back. It still needs its position and Nav2.
