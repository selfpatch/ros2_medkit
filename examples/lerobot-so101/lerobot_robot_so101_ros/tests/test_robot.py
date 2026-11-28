# Copyright 2026 ahmedsleem109
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The robot against a fake driver over real rclpy (needs a sourced ROS 2 workspace)."""

import os
import threading
import time
import uuid

from lerobot_robot_so101_ros import ROSCameraConfig, SO101ROS, SO101ROSConfig
import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Image, JointState  # noqa: E402

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


class FakeDriver:
    """Publishes observations on demand and records the commands, in its own context."""

    def __init__(self, ns):
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('fake_driver', namespace=ns, context=self.context)
        self.joints = self.node.create_publisher(JointState, f'{ns}/joint_states', 10)
        self.image = self.node.create_publisher(Image, f'{ns}/cam/image', 10)
        self.commands = []
        self.got = threading.Event()
        self.node.create_subscription(JointState, f'{ns}/joint_command', self._on_command, 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_command(self, msg):
        self.commands.append(msg)
        self.got.set()

    def publish(self, sec, value, parts=('joints', 'image'), names=JOINTS):
        stamp = rclpy.time.Time(seconds=sec).to_msg()
        if 'joints' in parts:
            msg = JointState(name=list(reversed(names)), position=[0.0] * 5 + [value])
            msg.header.stamp = stamp
            self.joints.publish(msg)
        if 'image' in parts:
            img = Image(height=2, width=3, encoding='rgb8', step=9)
            img.header.stamp = stamp
            img.data = bytes([int(value) % 256] * 18)
            self.image.publish(img)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()
        self.thread.join(timeout=5)


@pytest.fixture
def setup():
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    ns = f'/t{uuid.uuid4().hex[:8]}'
    driver = FakeDriver(ns)
    config = SO101ROSConfig(
        id='test',
        namespace=ns,
        cameras={'cam': ROSCameraConfig(topic='cam/image', width=3, height=2)},
        node_name=f'_robot_{uuid.uuid4().hex[:6]}',
        connect_timeout_s=10.0,
        step_timeout_s=0.5,
    )
    robot = SO101ROS(config)
    yield driver, robot
    robot.disconnect()
    driver.close()


def connect(driver, robot):
    """Connect while the driver publishes its first observation (discovery takes a moment)."""
    stop = threading.Event()

    def feed():
        while not stop.is_set():
            driver.publish(1, 0.0)
            time.sleep(0.1)

    feeder = threading.Thread(target=feed, daemon=True)
    feeder.start()
    try:
        robot.connect()
    finally:
        stop.set()
        feeder.join()


def wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def test_features():
    robot = SO101ROS(SO101ROSConfig(id='x'))
    features = robot.observation_features
    assert [k for k in features if k.endswith('.pos')] == [f'{j}.pos' for j in JOINTS]
    assert features['wrist'] == (240, 320, 3) and features['overhead'] == (240, 320, 3)
    assert list(robot.action_features) == [f'{j}.pos' for j in JOINTS]


def test_bad_config():
    with pytest.raises(ValueError, match='gripper_joint'):
        SO101ROS(SO101ROSConfig(id='x', gripper_joint='claw'))
    with pytest.raises(ValueError, match='step_timeout_s'):
        SO101ROS(SO101ROSConfig(id='x', step_timeout_s=0.0))


def test_connect_times_out_without_driver():
    robot = SO101ROS(SO101ROSConfig(id='x', namespace='/nobody', connect_timeout_s=0.5,
                                    node_name=f'_robot_{uuid.uuid4().hex[:6]}'))
    with pytest.raises(ConnectionError, match='no complete observation'):
        robot.connect()
    assert not robot.is_connected


def test_observation_in_lerobot_units_by_joint_name(setup):
    driver, robot = setup
    connect(driver, robot)
    obs = robot.get_observation()
    # The driver sends the joints in reverse order: the gripper first, at 0 rad.
    assert obs['gripper.pos'] == pytest.approx(9.0909, abs=1e-3)  # 0 rad of (-0.1745, 1.7453)
    assert obs['shoulder_pan.pos'] == 0.0  # the driver's last value, 0 rad
    assert obs['cam'].shape == (2, 3, 3) and obs['cam'].flags.writeable


def test_action_answers_the_observation_with_its_stamp(setup):
    driver, robot = setup
    connect(driver, robot)
    robot.get_observation()
    robot.send_action({f'{j}.pos': 0.0 for j in JOINTS})
    assert wait_for(lambda: driver.commands)
    command = driver.commands[-1]
    assert (command.header.stamp.sec, command.header.stamp.nanosec) == (1, 0)
    assert command.name == JOINTS
    assert command.position[5] == pytest.approx(-0.17453292519943295)  # gripper 0 % = closed

    driver.publish(2, 0.0)
    assert wait_for(lambda: robot._latest[0] == (2, 0))
    robot.get_observation()
    robot.send_action({f'{j}.pos': 0.0 for j in JOINTS})
    assert wait_for(lambda: driver.commands[-1].header.stamp.sec == 2)


ACTION = {f'{j}.pos': 0.0 for j in JOINTS}


def test_after_an_action_waits_for_a_newer_observation_then_repeats(setup):
    driver, robot = setup
    connect(driver, robot)
    robot.get_observation()
    robot.send_action(ACTION)
    # A repeat of the same stamp is not a new observation: the robot waits out step_timeout_s.
    driver.publish(1, 50.0)
    start = time.monotonic()
    obs = robot.get_observation()
    assert time.monotonic() - start >= 0.45
    assert obs['cam'][0, 0, 0] == 0  # still the first one
    assert robot.observation_repeated

    robot.send_action(ACTION)
    threading.Timer(0.1, driver.publish, args=(3, 7.0)).start()
    start = time.monotonic()
    obs = robot.get_observation()
    assert time.monotonic() - start < 0.45
    assert obs['cam'][0, 0, 0] == 7
    assert not robot.observation_repeated


def test_without_an_action_returns_at_once(setup):
    driver, robot = setup
    connect(driver, robot)
    robot.get_observation()
    start = time.monotonic()
    robot.get_observation()  # lerobot-rollout reads twice before its first action
    assert time.monotonic() - start < 0.2


def test_incomplete_observation_is_not_used(setup):
    driver, robot = setup
    connect(driver, robot)
    robot.get_observation()
    robot.send_action(ACTION)
    driver.publish(4, 9.0, parts=('joints',))  # no image with this stamp
    obs = robot.get_observation()
    assert obs['cam'][0, 0, 0] == 0


def test_send_action_needs_every_joint(setup):
    driver, robot = setup
    connect(driver, robot)
    with pytest.raises(ValueError, match='gripper.pos'):
        robot.send_action({f'{j}.pos': 0.0 for j in JOINTS[:-1]})


def test_leaves_the_default_context_alone(setup):
    driver, robot = setup
    connect(driver, robot)
    rclpy.init()
    try:
        assert rclpy.ok()
        robot.disconnect()
        assert rclpy.ok()  # the robot shut down its own context only
    finally:
        rclpy.try_shutdown()


def test_values_round_trip_through_the_wire(setup):
    driver, robot = setup
    connect(driver, robot)
    robot.get_observation()
    action = {f'{j}.pos': v for j, v in zip(JOINTS, [10.0, -20.0, 30.0, 0.0, 5.0, 50.0])}
    robot.send_action(action)
    assert wait_for(lambda: driver.commands)
    sent = np.array(driver.commands[-1].position)
    assert np.degrees(sent[:5]) == pytest.approx([10.0, -20.0, 30.0, 0.0, 5.0])
    low, high = -0.17453292519943295, 1.7453292519943295
    assert sent[5] == pytest.approx(low + 0.5 * (high - low))


def test_camera_sources_name_the_publishing_node(setup):
    driver, robot = setup
    connect(driver, robot)
    expected = {'cam': driver.node.get_fully_qualified_name()}
    assert wait_for(lambda: robot.camera_sources == expected), robot.camera_sources
