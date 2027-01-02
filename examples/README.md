# Examples

Complete setups that run as they are: one `docker compose up` per example, built from this
repository's tree.

| Example | What it shows |
|---|---|
| [`husarion_ugv/`](husarion_ugv/README.md) | A Husarion Panther or Lynx driving in Husarion's Gazebo, read by Medkit with the Husarion plugin, with MCAP recordings around confirmed faults, a script that raises the plugin's driver and platform faults, and an optional connection to selfpatch Platform. |
| [`lerobot-so101/`](lerobot-so101/README.md) | A simulated SO-101 arm on ROS 2, driven by a LeRobot ACT policy that picks up a cube. Medkit shows the ROS 2 side and the LeRobot side in one entity tree, and each fault lands on its entity with its own recording. |
| [`offline_mission/`](offline_mission/README.md) | A simulated solar farm in Gazebo and an inspection robot that drives along the rows with Nav2 and takes images of the panels, with a camera on its own network cable. Medkit checks the robot before the mission and starts it. The robot has no network in the field, and a fault from there is in the list when it is back. A camera cable that gets loose on the way can be started with the REST API, and a guide goes from the failed mission to this cable. |
