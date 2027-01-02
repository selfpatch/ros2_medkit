# Why did it stop?

The robot comes back to the depot earlier than planned, with a red lamp and without all of its images. Nobody
was there when it happened. This guide finds the reason with the REST API, from the failed mission down to
the part that is broken.

Start the example, see the [README](../README.md#run-it). You need `curl` and `jq`:

```bash
API=http://localhost:8080/api/v1
```

## Let a mission fail

The app `simulator` loosens the cable of the inspection camera. Then start a mission and keep its `id`:

```bash
curl -s -X POST $API/apps/simulator/operations/start_fault/executions \
  -H 'Content-Type: application/json' -d '{"parameters": {"fault": "camera-cable-loose"}}' | jq .parameters
MISSION=$API/apps/mission_controller/operations/start_mission/executions
ID=$(curl -s -X POST $MISSION \
  -H 'Content-Type: application/json' -d '{"parameters": {"route": "short"}}' | jq -r .id)
```

The robot leaves its network after a few seconds. This waits until it is back in its dock and the mission has
ended, about three minutes:

```bash
while STATUS=$(curl -s -m 2 $MISSION/$ID | jq -r .status); [ -z "$STATUS" ] || [ "$STATUS" = running ]; do
  sleep 2
done
echo $STATUS      # failed
```

`null` means that the mission did not start, because the robot was not ready. The check below says why.

## Can it go out again?

Ask the check from [Is the robot ready?](ready.md):

```bash
curl -s -X POST $API/apps/commands/operations/preflight/executions \
  -H 'Content-Type: application/json' -d '{}' | jq .parameters.problems
```

```json
[
  {
    "app": "mission_controller",
    "text": "the fault MISSION_ABORTED is open: mission 5d0c7b1e aborted in row 17: NO_IMAGES, 6 of 12 images"
  }
]
```

No. And the text says what happened: the robot gave up in row 17, because it got no images any more. 6 of
the 12 were taken. `commands/start_mission` refuses with the same text.

Only `commands/start_mission` looks at the faults. The action of the mission controller, which this guide used
above, starts also with an open fault. When that mission fails too, the fault gets its text, but keeps the values
and the recording of the first one. So clear the fault before the next mission.

The mission itself knows less, and not for long:

```bash
curl -s $MISSION/$ID | jq .status      # "failed"
```

The gateway forgets a finished action after 5 minutes and does not return its result. The fault stays until
somebody clears it, also when the robot is in the field for hours.

## What happened before?

Ask for the faults of all apps, also for those that are over:

```bash
curl -s "$API/faults?status=all" | jq '.items[] | {fault_code, status, description, at: (.last_occurred | todate)}'
```

```json
{
  "fault_code": "MISSION_ABORTED",
  "status": "CONFIRMED",
  "description": "mission 5d0c7b1e aborted in row 17: NO_IMAGES, 6 of 12 images",
  "at": "2027-01-02T08:21:47Z"
}
{
  "fault_code": "NO_IMAGES",
  "status": "HEALED",
  "description": "no image from the inspection camera for 2.1 s",
  "at": "2027-01-02T08:21:47Z"
}
```

The app `inspection` reported `NO_IMAGES` at the same moment. This fault is over, because there are images again. So
a look at the camera now would find nothing.

## Which part was it?

A fault keeps the last values of the robot from the moment in which it happened. The state of the camera driver
is one of them:

```bash
curl -s $API/apps/inspection/faults/NO_IMAGES | jq '.environment_data.snapshots[]
  | select(."x-medkit".topic == "/inspection_camera/status") | .data | {connected}'
```

```json
{
  "connected": false
}
```

The driver was running, but its network interface had no link. So it is not the software that looks for dirty
panels, and not the driver: it is the cable, its plug, or a camera without power.

## See it in the recording

Both faults share one recording, from 10 s before until 10 s after them. It is in the list of both apps with the
same `id`. Download the newest one:

```bash
RECORDINGS=$API/apps/mission_controller/bulk-data/rosbags
RECORDING=$(curl -s $RECORDINGS | jq -r '.items | sort_by(.creation_date) | last | .id')
curl -s -o mission.mcap $RECORDINGS/$RECORDING
```

Open `mission.mcap` in [Foxglove](https://foxglove.dev). The file contains the message types of the example, so
nothing else is needed. These three topics tell the story:

| Topic | What to see |
|---|---|
| `/inspection_camera/status` | `connected` turns to false, comes back for less than a second and stays false. A plug that moves |
| `/inspection/status` | `image_age_s` grows from that moment on, `images_ok` turns to false after 2 s |
| `/mission_controller/state` | `abort_reason` is `NO_IMAGES`, and the `phase` turns to `returning` |

## Repair it, then clear the fault

A wrong request first. The fault belongs to the mission controller, so it cannot be cleared in another app:

```bash
curl -s -X DELETE $API/apps/inspection/faults/MISSION_ABORTED | jq .message
```

```json
"Fault not found"
```

In the right app the answer is empty, and the robot is ready again:

```bash
curl -s -X DELETE $API/apps/mission_controller/faults/MISSION_ABORTED
```

To clear a fault does not repair anything. The cable is still loose, and the next mission ends in the same
place. On a real robot somebody replaces the cable now. Here the simulator does it, and it clears
the open faults as well:

```bash
curl -s -X POST $API/apps/simulator/operations/reset_robot/executions \
  -H 'Content-Type: application/json' -d '{}' | jq .parameters
```

The next mission comes home with 12 of 12 images.
