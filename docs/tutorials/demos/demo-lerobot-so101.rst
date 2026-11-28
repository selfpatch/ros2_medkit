LeRobot SO-101 Example
======================

A simulated SO-101 arm on ROS 2, driven by a LeRobot ACT policy: it picks up a cube.
The setup is the one a LeRobot user with a ROS 2 robot runs. The arm's driver is a
ROS 2 node with joint states, joint commands and camera images on topics, and
``lerobot-rollout`` drives it through a LeRobot robot plugin for those topics.

The example lives in the repository, in
`examples/lerobot-so101 <https://github.com/selfpatch/ros2_medkit/tree/main/examples/lerobot-so101>`_.
Its README covers running it with Docker Compose, the robot plugin, and how to train the
policy checkpoint on one GPU.

- 🐳 Docker Compose deployment, MuJoCo simulation, no GPU needed to run
- 🤖 LeRobot ACT policy through ``lerobot-rollout``, the same topics as a real SO-101 driver
