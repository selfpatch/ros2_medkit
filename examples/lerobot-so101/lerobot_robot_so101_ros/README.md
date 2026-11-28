# lerobot_robot_so101_ros

LeRobot robot plugin `so101_ros`: an SO-101 arm whose driver speaks ROS 2
(`sensor_msgs/JointState` in radians, `sensor_msgs/Image` rgb8). Part of
`examples/lerobot-so101`; see its README for what the robot does and its options.

```bash
pip install .
lerobot-rollout --robot.type=so101_ros --robot.id=so101 --policy.path=<checkpoint> ...
```

rclpy and the ROS messages come from a sourced ROS 2 workspace (Jazzy or newer, Python 3.12).
