# LeRobot SO-101 example: so101-nexus MuJoCo simulation on ROS 2 Jazzy, driven by
# lerobot-rollout through the so101_ros robot plugin.
# Build from the repository root (docker-compose.yml does): docker build -f examples/lerobot-so101/Dockerfile .
# Jazzy ships Python 3.12, which LeRobot needs, so rclpy and LeRobot share one interpreter.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y \
    python3-pip python3-venv python3-colcon-common-extensions \
    libegl1 libgl1 libgl1-mesa-dri libosmesa6 ffmpeg curl jq \
    && rm -rf /var/lib/apt/lists/*

# LeRobot in a venv that still sees the ROS 2 Python packages (rclpy, messages).
ENV VIRTUAL_ENV=/opt/lerobot_venv
RUN python3 -m venv --system-site-packages ${VIRTUAL_ENV}
ENV PATH=${VIRTUAL_ENV}/bin:${PATH}
# CPU-only torch keeps the image small; ACT inference runs on the CPU in lockstep.
RUN pip install --no-cache-dir torch==2.15.0 torchvision==0.29.2 \
      --index-url https://download.pytorch.org/whl/cpu
COPY examples/lerobot-so101/requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir -r /tmp/requirements.txt
# The robot plugin: lerobot-rollout --robot.type=so101_ros
COPY examples/lerobot-so101/lerobot_robot_so101_ros/ /tmp/lerobot_robot_so101_ros/
RUN pip install --no-cache-dir /tmp/lerobot_robot_so101_ros && rm -rf /tmp/lerobot_robot_so101_ros

# MuJoCo renders off-screen (no GPU runtime needed).
ENV MUJOCO_GL=egl

ENV COLCON_WS=/opt/example_ws
COPY examples/lerobot-so101/ros/lerobot_so101_example/ ${COLCON_WS}/src/lerobot_so101_example/
WORKDIR ${COLCON_WS}
# colcon with the venv's Python, so the node scripts start in the venv and can import LeRobot.
RUN bash -c "source /opt/ros/jazzy/setup.bash && python3 -m colcon build"

CMD ["bash", "-c", "source /opt/example_ws/install/setup.bash && exec ros2 launch lerobot_so101_example example.launch.py"]
