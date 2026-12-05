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

"""`--robot.type=so101_ros`: LeRobot drives an SO-101 whose driver speaks ROS 2.

The driver publishes `sensor_msgs/JointState` (radians) and one
`sensor_msgs/Image` (rgb8) per camera, all with the stamp of the moment they
describe, and takes `sensor_msgs/JointState` position targets. The robot puts
the joint states and images that share a stamp together into one observation,
in LeRobot's SO-101 units, and sends each action with the stamp of the
observation it answers. A driver that steps only when that command arrives
(the example's simulation) then runs in lockstep with the policy.

rclpy runs in a context of its own, on a thread of its own: an `rclpy.init()`
elsewhere in the process, before or after, is not touched, and neither are
the process's signal handlers, but while `connect()` runs (below).

`camera_sources` names, for each camera, the ROS 2 node that publishes its
images (from the ROS graph, looked up until the graph knows it). lerobot-medkit
reports a frozen camera on that node's app.

`connect()` returns once the command publisher has matched every subscription
the graph shows on the command topic, those of `match_nodes` among them (the
fault manager, for recordings that hold a run's first command), or after
`match_timeout_s`. A shutdown signal at any point in `connect()` ends that wait
at once: from its start to its end, `connect()` chains the handlers of
`SHUTDOWN_SIGNALS` (LeRobot's), which still run.
"""

import contextlib
import logging
import signal
import threading
import time

from lerobot.robots.robot import Robot
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected
import numpy as np

from .config import SO101ROSConfig
from .units import check_gripper_limits, to_lerobot, to_ros

logger = logging.getLogger(__name__)

# Observations kept while their parts arrive. Parts of an older stamp than a
# complete observation can never complete, so they are dropped then.
MAX_PARTIAL = 16
# The signals LeRobot's ProcessSignalHandler stops on.
SHUTDOWN_SIGNALS = ('SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT')


def _key(stamp):
    return (stamp.sec, stamp.nanosec)


class _ShutdownFlag:
    """Set by a shutdown signal.

    Holds no lock: the handler runs on the main thread between bytecodes, and
    that thread may hold any lock it took when the signal came.
    """

    def __init__(self):
        self._set = False

    def trigger(self):
        self._set = True

    def is_set(self):
        return self._set


@contextlib.contextmanager
def _set_on_shutdown_signal(flag):
    """Set `flag` on a shutdown signal inside the block; the handler in place still runs."""
    previous = {}
    try:
        for name in SHUTDOWN_SIGNALS:
            number = getattr(signal, name, None)
            handler = None if number is None else signal.getsignal(number)
            if not callable(handler):
                continue  # the default action, or ignored: nothing to chain

            def chained(signum, frame, handler=handler):
                flag.trigger()
                handler(signum, frame)

            # Noted before the swap: a signal from here on still finds it restored.
            previous[number] = handler
            try:
                signal.signal(number, chained)
            except (ValueError, OSError):  # not the main thread
                del previous[number]
        yield
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)


class SO101ROS(Robot):

    config_class = SO101ROSConfig
    name = 'so101_ros'

    def __init__(self, config: SO101ROSConfig):
        super().__init__(config)
        self.config = config
        joints = list(config.joints)
        if not joints or len(set(joints)) != len(joints):
            raise ValueError(f'joints must be distinct names, got {joints!r}')
        if config.gripper_joint not in joints:
            raise ValueError(f'gripper_joint {config.gripper_joint!r} is not in joints {joints!r}')
        check_gripper_limits(config.gripper_limits_rad)
        for key in ('connect_timeout_s', 'step_timeout_s'):
            if not getattr(config, key) > 0:
                raise ValueError(f'{key} must be > 0, got {getattr(config, key)!r}')
        timeout = config.match_timeout_s
        if isinstance(timeout, bool) or not isinstance(timeout, (int, float)):
            raise ValueError(f'match_timeout_s: expected a number, got {timeout!r}')
        if not 0.0 <= timeout <= 120.0:
            raise ValueError(f'match_timeout_s: {timeout} is not in [0.0, 120.0]')
        for node in config.match_nodes:
            if not node.startswith('/'):
                raise ValueError(f'match_nodes: {node!r} is not a fully qualified node name')
        for name, camera in config.cameras.items():
            if not camera.topic or camera.width < 1 or camera.height < 1:
                raise ValueError(f'camera {name!r} needs a topic and a positive width and height')
        self._joints = joints
        self._gripper = joints.index(config.gripper_joint)
        self._context = None
        self._node = None
        self._executor = None
        self._spinner = None
        self._command_pub = None
        self._cond = threading.Condition()
        self._partial = {}  # stamp key -> {'joints': msg, <camera>: msg}
        self._latest = None  # (stamp key, stamp, positions in LeRobot units, {camera: image})
        self._returned = None  # the observation get_observation() returned last
        self._commanded = False  # an action was sent since then: the driver owes a new observation
        self._repeating = False
        # True while get_observation() returns its last observation again: frames that
        # repeat on purpose, which lerobot-medkit does not count as a frozen camera.
        self.observation_repeated = False
        self._logged = set()
        self._camera_topics = {}
        self._camera_sources = {}  # camera name -> fully qualified name of its publisher

    # -- features --
    @property
    def observation_features(self) -> dict:
        motors = {f'{joint}.pos': float for joint in self._joints}
        cameras = {name: (c.height, c.width, 3) for name, c in self.config.cameras.items()}
        return {**motors, **cameras}

    @property
    def action_features(self) -> dict:
        return {f'{joint}.pos': float for joint in self._joints}

    # -- connection --
    @property
    def is_connected(self) -> bool:
        return self._node is not None

    @property
    def is_calibrated(self) -> bool:
        return True  # the driver is calibrated; LeRobot has nothing to calibrate here

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        stop = _ShutdownFlag()  # set by a shutdown signal while connect() runs
        with _set_on_shutdown_signal(stop):
            self._connect(stop)

    def _connect(self, stop):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image, JointState

        self._context = rclpy.Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = rclpy.create_node(
                self.config.node_name, namespace='/', context=self._context
            )
            ns = self.config.namespace.rstrip('/')

            def topic(name):
                return name if name.startswith('/') else f'{ns}/{name}'

            self._command_pub = node.create_publisher(
                JointState, topic(self.config.joint_command_topic), 10
            )
            node.create_subscription(
                JointState,
                topic(self.config.joint_states_topic),
                lambda msg: self._on_part('joints', msg),
                10,
            )
            for name, camera in self.config.cameras.items():
                self._camera_topics[name] = topic(camera.topic)
                node.create_subscription(
                    Image, topic(camera.topic), lambda msg, n=name: self._on_part(n, msg), 10
                )
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(node)
            self._node = node
            self._spinner = threading.Thread(
                target=self._spin, name=f'{self.config.node_name}_spin', daemon=True
            )
            self._spinner.start()
            with self._cond:
                ready = self._cond.wait_for(
                    lambda: self._latest is not None, timeout=self.config.connect_timeout_s
                )
            if not ready:
                raise ConnectionError(
                    f'no complete observation from {ns} within {self.config.connect_timeout_s} s '
                    f'(joint states on {topic(self.config.joint_states_topic)} and every camera '
                    'with the same stamp)'
                )
            self._wait_for_command_subscribers(stop)
        except BaseException:
            self.disconnect()
            raise
        logger.info('%s connected to %s', self, ns)

    def _wait_for_command_subscribers(self, stop):
        """Wait until the command publisher matches every subscription the graph shows.

        At most `match_timeout_s`, and not at all once `stop` is set; the nodes of
        `match_nodes` must be among them. A command sent before a subscription
        matches never reaches it.
        """
        timeout = self.config.match_timeout_s
        if timeout <= 0:
            return
        topic = self._command_pub.topic_name
        deadline = time.monotonic() + timeout
        while not stop.is_set():
            infos = self._node.get_subscriptions_info_by_topic(topic)
            nodes = {f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in infos}
            missing = sorted(set(self.config.match_nodes) - nodes)
            matched = self._command_pub.get_subscription_count()
            if not missing and matched >= len(infos):
                return
            if time.monotonic() >= deadline:
                logger.warning(
                    'commands on %s start after %.1f s (match_timeout_s) with %d of %d '
                    'subscriptions matched%s: the first ones can be lost to the others',
                    topic, timeout, matched, len(infos),
                    f', {missing} not found' if missing else '',
                )
                return
            # Discovery and matching run on DDS threads: this polls their result.
            time.sleep(0.02)

    @property
    def camera_sources(self):
        """Name, for each camera, the one node that publishes its images.

        A camera is left out while the graph shows no publisher, several, or one
        whose node it does not know yet (`_NODE_NAME_UNKNOWN_`): it is looked up
        again on the next read.
        """
        if self._node is not None:
            for name, topic in self._camera_topics.items():
                if name in self._camera_sources:
                    continue
                nodes = {
                    f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                    for info in self._node.get_publishers_info_by_topic(topic)
                }
                if len(nodes) == 1 and '_UNKNOWN_' not in next(iter(nodes)):
                    self._camera_sources[name] = nodes.pop()
                elif len(nodes) > 1:
                    self._log_once(
                        f'sources-{name}', logging.WARNING,
                        'camera %s: %d publishers on %s, its entity is not known',
                        name, len(nodes), topic,
                    )
        return dict(self._camera_sources)

    def _spin(self):
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass

    def disconnect(self) -> None:
        # Not decorated: it also cleans up after a connect() that failed half way.
        if self._executor is not None:
            self._executor.shutdown()
        if self._node is not None:
            self._node.destroy_node()
        if self._context is not None:
            self._context.try_shutdown()
        if self._spinner is not None:
            self._spinner.join(timeout=5.0)
        self._context = self._node = self._executor = self._spinner = None
        self._command_pub = None

    # -- observations --
    def _log_once(self, key, level, message, *args):
        if key not in self._logged:
            self._logged.add(key)
            logger.log(level, message, *args)

    def _on_part(self, part, msg):
        # On the spin thread.
        key = _key(msg.header.stamp)
        with self._cond:
            if self._latest is not None and key <= self._latest[0]:
                return  # a repeat of the latest observation, or older
            parts = self._partial.setdefault(key, {})
            parts[part] = msg
            if len(parts) < 1 + len(self.config.cameras):
                while len(self._partial) > MAX_PARTIAL:
                    del self._partial[min(self._partial)]
                return
            observation = self._assemble(parts)
            self._partial = {k: v for k, v in self._partial.items() if k > key}
            if observation is None:
                return
            self._latest = (key, msg.header.stamp, *observation)
            self._cond.notify_all()

    def _assemble(self, parts):
        joints = parts['joints']
        index = {name: i for i, name in enumerate(joints.name)}
        missing = [j for j in self._joints if j not in index]
        if missing or len(joints.position) < len(joints.name):
            self._log_once(
                'joints', logging.ERROR, 'joint states without %s: observation dropped', missing
            )
            return None
        radians = [joints.position[index[j]] for j in self._joints]
        positions = to_lerobot(radians, self._gripper, self.config.gripper_limits_rad)
        images = {}
        for name, camera in self.config.cameras.items():
            msg = parts[name]
            if msg.encoding != 'rgb8' or (msg.height, msg.width) != (camera.height, camera.width):
                self._log_once(
                    f'image-{name}',
                    logging.ERROR,
                    'camera %s sends %s %dx%d, expected rgb8 %dx%d: observation dropped',
                    name, msg.encoding, msg.width, msg.height, camera.width, camera.height,
                )
                return None
            images[name] = (
                np.frombuffer(msg.data, dtype=np.uint8)
                .reshape(msg.height, msg.step // 3, 3)[:, : msg.width]
                .copy()
            )
        return positions, images

    @check_if_not_connected
    def get_observation(self) -> dict:
        """Return the newest observation.

        After an action, it waits up to `step_timeout_s` for an observation
        newer than the last one returned: the one that shows the action's
        effect. Without one in time (the driver is slow, or holds the arm
        between episodes) the last observation is returned again, with one
        warning until observations come again.
        """
        def newer():
            return self._returned is None or self._latest[0] != self._returned[0]

        with self._cond:
            if self._commanded:
                fresh = self._cond.wait_for(newer, timeout=self.config.step_timeout_s)
            else:
                fresh = True  # nothing sent since the last observation: nothing to wait for
            latest = self._latest
            self._commanded = False
        if not fresh and not self._repeating:
            self._repeating = True
            logger.warning(
                'no new observation for %.1f s: repeating the last one', self.config.step_timeout_s
            )
        elif fresh and self._repeating:
            self._repeating = False
            logger.info('observations come again')
        self.observation_repeated = not fresh
        self._returned = latest
        _, _, positions, images = latest
        observation = {f'{j}.pos': float(v) for j, v in zip(self._joints, positions)}
        observation.update(images)
        return observation

    # -- actions --
    @check_if_not_connected
    def send_action(self, action: dict) -> dict:
        from sensor_msgs.msg import JointState

        try:
            values = [float(action[f'{joint}.pos']) for joint in self._joints]
        except KeyError as error:
            raise ValueError(f'action without {error.args[0]}: got {sorted(action)}') from None
        radians = to_ros(values, self._gripper, self.config.gripper_limits_rad)
        command = JointState()
        # The stamp of the observation this action answers: a lockstep driver
        # steps only on the command for its latest observation.
        command.header.stamp = (self._returned or self._latest)[1]
        command.name = list(self._joints)
        command.position = [float(v) for v in radians]
        self._command_pub.publish(command)
        with self._cond:
            self._commanded = True
        return {f'{j}.pos': v for j, v in zip(self._joints, values)}
