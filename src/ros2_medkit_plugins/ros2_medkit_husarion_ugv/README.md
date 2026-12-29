# ros2_medkit_husarion_ugv

Gateway plugin for Medkit that shows a Husarion UGV (Panther, Lynx) as SOVD
components with data and faults. It reads only the topics that the Husarion
driver (`husarion_ugv_ros`, branch `ros2`) already publishes. Nothing changes on
the robot.

The reference (components, topics, fault catalogue, staleness, data items,
configuration, report load, the virtual UGV) is the design page:
[`design/index.rst`](design/index.rst).

## Requirements

The package needs `ros-<distro>-husarion-ugv-msgs` (Humble 2.2.2, Jazzy 2.3.2).
That package is not released for Lyrical: there the package declares no
dependency on it and builds nothing. The ros2_medkit images for Humble and Jazzy
contain `ros-<distro>-husarion-ugv-msgs`.

## Build

The plugin is part of the ros2_medkit workspace:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to ros2_medkit_husarion_ugv
```

## Use

Load the plugin from the gateway parameters. `plugins.husarion.path` is the path of
`libros2_medkit_husarion_ugv.so`; every other key is optional. See
`config/example_params.yaml`:

```yaml
ros2_medkit_gateway:
  ros__parameters:
    plugins: ["husarion"]
    plugins.husarion.path: "<install prefix>/lib/ros2_medkit_husarion_ugv/libros2_medkit_husarion_ugv.so"
    plugins.husarion.model: "panther"   # or "lynx"
```

The robot then appears as the components `husarion_ugv` (platform), `husarion_ugv_front_driver`,
`husarion_ugv_rear_driver`, `husarion_ugv_battery` and `husarion_ugv_computer`. Their faults are at
`GET /api/v1/components/{id}/faults`, their data at `GET /api/v1/components/{id}/data`.

## Integration tests

```bash
src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/docker/run_integration_tests.sh
HUSARION_IT_DISTRO=humble src/ros2_medkit_plugins/ros2_medkit_husarion_ugv/docker/run_integration_tests.sh
```

The script builds the gateway, the fault manager and the plugin from this tree into
a Docker image, then runs the real gateway and fault manager with a virtual UGV
(`test/sim/virtual_ugv.py`) and asserts over HTTP. `HUSARION_IT_STAGES="1 3"` runs
some stages.
