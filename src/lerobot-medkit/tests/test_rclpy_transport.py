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

"""RclpyTransport over real rclpy. Needs a sourced ROS 2 workspace."""

import json
import os
import signal
import subprocess
import sys
import textwrap
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')

from lerobot_medkit.rclpy_transport import RclpyTransport  # noqa: E402, I100
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

SETUP = {'version': 1, 'component': {'id': 'so101-lerobot'}, 'apps': []}


class Listener:
    """A late-joining, transient-local subscriber, like the gateway plugin, in its own context."""

    def __init__(self, topic):
        self.messages = []
        self.cond = threading.Condition()
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node(f'listener_{uuid.uuid4().hex[:6]}', context=self.context)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, topic, self._on_message, qos)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_message(self, msg):
        with self.cond:
            self.messages.append(json.loads(msg.data))
            self.cond.notify_all()

    def wait(self, count=1, timeout=10.0):
        with self.cond:
            return self.cond.wait_for(lambda: len(self.messages) >= count, timeout=timeout)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()
        self.thread.join(timeout=5)


@pytest.fixture
def topic():
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    return f'/t{uuid.uuid4().hex[:8]}/setup'


def name():
    return f'_lerobot_medkit_{uuid.uuid4().hex[:6]}'


def test_a_late_subscriber_gets_the_description(topic):
    transport = RclpyTransport(node_name=name(), setup_topic=topic)
    transport.describe(SETUP)
    listener = Listener(topic)  # joins after the publish, like a gateway started later
    try:
        assert listener.wait()
        got = listener.messages[0]
        assert got['component'] == SETUP['component']
        assert got['node'] == transport.node.get_fully_qualified_name()
        assert got['node'].startswith('/_lerobot_medkit_')
    finally:
        listener.close()
        transport.close()


def test_leaves_the_default_context_alone(topic):
    transport = RclpyTransport(node_name=name(), setup_topic=topic)
    rclpy.init()  # the user's own rclpy, after attach()
    try:
        assert rclpy.ok()
        transport.close()
        assert rclpy.ok()
    finally:
        rclpy.try_shutdown()


def test_two_transports_close_one_keeps_the_other(topic):
    first = RclpyTransport(node_name=name(), setup_topic=topic)
    second = RclpyTransport(node_name=name(), setup_topic=topic)
    first.close()
    second.describe(SETUP)
    listener = Listener(topic)
    try:
        assert listener.wait()
        assert listener.messages[0]['node'] == second.node.get_fully_qualified_name()
    finally:
        listener.close()
        second.close()


def test_through_a_node_of_your_own(topic):
    rclpy.init()
    node = rclpy.create_node(name())
    try:
        transport = RclpyTransport(node=node, setup_topic=topic)
        transport.describe(SETUP)
        listener = Listener(topic)
        try:
            assert listener.wait()
        finally:
            listener.close()
        transport.close()
        assert rclpy.ok()  # the caller's context stays
        node.destroy_node()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_signals_keep_their_python_behaviour(sig):
    # SIGINT must still raise KeyboardInterrupt (lerobot-rollout stops on it), and
    # SIGTERM still end the process: the transport installs no signal handler.
    code = textwrap.dedent(
        """
        import sys, time
        from lerobot_medkit.rclpy_transport import RclpyTransport
        t = RclpyTransport(node_name='_lerobot_medkit_sig')
        try:
            # Inside the try: a signal right after 'ready' must find the handler in place.
            print('ready', flush=True)
            time.sleep(30)
        except KeyboardInterrupt:
            print('interrupted', flush=True)
            t.close()
            sys.exit(0)
        """
    )
    process = subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE, text=True)
    try:
        assert process.stdout.readline().strip() == 'ready'
        process.send_signal(sig)
        out, _ = process.communicate(timeout=20)
    finally:
        process.kill()
    if sig == signal.SIGINT:
        assert process.returncode == 0 and 'interrupted' in out
    else:
        assert process.returncode == -signal.SIGTERM


def test_arrays_images_and_numbers_arrive_as_sent(topic):
    import numpy as np
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float32, Float32MultiArray

    ns = topic.rsplit('/', 1)[0]
    got = {}
    cond = threading.Condition()
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node(f'sub_{uuid.uuid4().hex[:6]}', context=context)
    for key, kind in (('state', Float32MultiArray), ('image', Image), ('ms', Float32)):
        def on(msg, key=key):
            with cond:
                got[key] = msg
                cond.notify_all()
        node.create_subscription(kind, f'{ns}/{key}', on, 10)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    transport = RclpyTransport(node_name=name(), setup_topic=topic)
    image = np.arange(2 * 3 * 4, dtype=np.float32).reshape(2, 3, 4)  # C, H, W
    try:
        def publish_until_received():
            transport.publish_array(f'{ns}/state', np.array([1.5, -2.0]), labels=('a', 'b'))
            transport.publish_image(f'{ns}/image', image)
            transport.publish_number(f'{ns}/ms', 87.5)
            with cond:
                return cond.wait_for(lambda: len(got) == 3, timeout=0.5)

        deadline = time.monotonic() + 15
        while not publish_until_received():
            assert time.monotonic() < deadline, f'received only {sorted(got)}'
        assert list(got['state'].data) == [1.5, -2.0]
        assert got['state'].layout.dim[0].label == 'a,b'
        msg = got['image']
        assert (msg.height, msg.width, msg.encoding, msg.step) == (3, 4, '32FC2', 4 * 2 * 4)
        hwc = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(3, 4, 2)
        assert (np.transpose(hwc, (2, 0, 1)) == image).all()
        assert got['ms'].data == 87.5
    finally:
        transport.close()
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        thread.join(timeout=5)


@pytest.mark.parametrize('component', ['so101-lerobot', '101-lerobot', '_x-lerobot', 'a' * 256])
def test_every_topic_name_is_one_rclpy_accepts(component):
    # The names rclpy would refuse on create_publisher: the LeRobot side of every
    # recording would then be missing.
    from lerobot_medkit import from_dict
    from lerobot_medkit.entities import topic_names
    from rclpy.validate_full_topic_name import validate_full_topic_name

    features = ['observation.state', 'observation.images.wrist-left', 'observation.images.0',
                'observation.images._hidden', 'observation.images.' + 'c' * 200]
    config = from_dict({'component_id': component})
    for topic in topic_names(config, component, features)[0].values():
        validate_full_topic_name(topic)  # raises InvalidTopicNameException
