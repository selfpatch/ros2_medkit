# LeRobot SO-101 example: so101-nexus MuJoCo simulation on ROS 2 Jazzy, driven by
# lerobot-rollout through the so101_ros robot plugin, with lerobot-medkit and
# ros2_medkit built from this repository.
# Build from the repository root (docker-compose.yml does): docker build -f examples/lerobot-so101/Dockerfile .
# Jazzy ships Python 3.12, which LeRobot needs, so rclpy and LeRobot share one interpreter.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y \
    python3-pip python3-venv python3-colcon-common-extensions \
    libegl1 libgl1 libgl1-mesa-dri libosmesa6 ffmpeg curl jq \
    && rm -rf /var/lib/apt/lists/*

# LeRobot in a venv that still sees the ROS 2 Python packages (rclpy, messages).
# Before ros2_medkit: a change there does not download torch again.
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

# ros2_medkit from this checkout, only the packages the example runs and what they
# need: the gateway with its lerobot plugin, the fault manager and the diagnostic
# bridge. Copied one by one, so an edit elsewhere in src/ (src/lerobot-medkit, say)
# does not rebuild them.
ENV MEDKIT_WS=/opt/medkit_ws
COPY src/ros2_medkit_cmake/ ${MEDKIT_WS}/src/ros2_medkit_cmake/
COPY src/ros2_medkit_msgs/ ${MEDKIT_WS}/src/ros2_medkit_msgs/
COPY src/ros2_medkit_serialization/ ${MEDKIT_WS}/src/ros2_medkit_serialization/
COPY src/ros2_medkit_fault_reporter/ ${MEDKIT_WS}/src/ros2_medkit_fault_reporter/
COPY src/ros2_medkit_fault_detection/ ${MEDKIT_WS}/src/ros2_medkit_fault_detection/
COPY src/ros2_medkit_fault_manager/ ${MEDKIT_WS}/src/ros2_medkit_fault_manager/
COPY src/ros2_medkit_diagnostic_bridge/ ${MEDKIT_WS}/src/ros2_medkit_diagnostic_bridge/
COPY src/ros2_medkit_action_status_bridge/ ${MEDKIT_WS}/src/ros2_medkit_action_status_bridge/
COPY src/ros2_medkit_log_bridge/ ${MEDKIT_WS}/src/ros2_medkit_log_bridge/
COPY src/ros2_medkit_gateway/ ${MEDKIT_WS}/src/ros2_medkit_gateway/
COPY src/ros2_medkit_plugins/ros2_medkit_lerobot/ ${MEDKIT_WS}/src/ros2_medkit_lerobot/
WORKDIR ${MEDKIT_WS}
# Built with the system Python, not the venv above.
RUN PATH=/usr/sbin:/usr/bin:/sbin:/bin bash -c "source /opt/ros/jazzy/setup.bash && apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y \
      --skip-keys='ament_cmake_clang_format ament_cmake_clang_tidy' && \
    rm -rf /var/lib/apt/lists/* && \
    MAKEFLAGS='-j 4' colcon build --parallel-workers 2 \
      --packages-up-to ros2_medkit_gateway ros2_medkit_lerobot \
      --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release && rm -rf build log src"

# lerobot-medkit, from this checkout (src/lerobot-medkit).
COPY src/lerobot-medkit/ /tmp/lerobot-medkit/
RUN pip install --no-cache-dir /tmp/lerobot-medkit && rm -rf /tmp/lerobot-medkit

# MuJoCo renders off-screen (no GPU runtime needed).
ENV MUJOCO_GL=egl

RUN mkdir -p /var/lib/ros2_medkit

ENV COLCON_WS=/opt/example_ws
COPY examples/lerobot-so101/ros/lerobot_so101_example/ ${COLCON_WS}/src/lerobot_so101_example/
WORKDIR ${COLCON_WS}
# colcon with the venv's Python, so the node scripts start in the venv and can import LeRobot.
RUN bash -c "source ${MEDKIT_WS}/install/setup.bash && python3 -m colcon build"

CMD ["bash", "-c", "source /opt/example_ws/install/setup.bash && exec ros2 launch lerobot_so101_example example.launch.py"]
