#!/usr/bin/env python3
# Copyright 2026 bburda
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

# Virtual Husarion UGV: publishes the topics husarion_ugv_ros publishes, with the
# driver's message types, QoS and rates, and nothing else. A test changes what it
# publishes by dropping JSON merge patches into the control directory; the
# publisher claims each file by renaming it to .claimed, applies it once, in name order, and
# deletes it. The file latched_published appears in the control directory once the latched topics
# are published. While a file named hold exists there, a claimed patch is kept unapplied and the
# file held appears; removing hold applies the patch. A test uses it to hold a claim open.
#
#   virtual_ugv.py --model panther --rate 20 --namespace ugv1 --ctl-dir /tmp/ugv_ctl
#
# Topics (husarion_ugv_hardware_interfaces/src/robot_system/system_ros_interface.cpp:86-98,
# husarion_ugv_battery, husarion_ugv_diagnostics):
#   hardware/robot_driver_state  RobotDriverState  KeepLast 5, at --rate
#   hardware/io_state            IOState           transient_local reliable, on change
#   hardware/e_stop              std_msgs/Bool     transient_local reliable, on change
#   battery/battery_status       sensor_msgs/BatteryState  KeepLast 5, 10 Hz
#   battery/charging_status      ChargingStatus    KeepLast 5, 10 Hz
#   system_status                SystemStatus      KeepLast 10, 5 Hz
#
# State keys of a merge patch (null deletes a key):
#   drivers.<name>.{voltage,current,temperature,heatsink_temperature}
#   drivers.<name>.fault_flag.<flag>, .script_flag.<flag>,
#   drivers.<name>.channel_1_motor_runtime_error.<flag>, ..channel_2..
#   drivers.<name>.{motor_states_data_timed_out,driver_state_data_timed_out,can_error,heartbeat_timeout}
#   platform.{write_pdo_cmds_error,read_pdo_motor_states_error,read_pdo_driver_state_error}
#   battery.{voltage,current,temperature,charge,percentage,power_supply_status,power_supply_health}
#   charging.{charging,current,current_battery_1,current_battery_2,charger_type}
#   system.{cpu_percent,cpu_temp,avg_load_percent,ram_usage_percent,disc_usage_percent}
#   io.<pin>, e_stop
#   publish.{driver_state,battery,charging,system,e_stop}  false stops that topic
#   flap  a list of paths such as "drivers.front.fault_flag.overvoltage": each of those booleans
#         flips on every driver state message

import argparse
import copy
import json
import os
import sys

from husarion_ugv_msgs.msg import (
    ChargingStatus,
    DriverStateNamed,
    IOState,
    RobotDriverState,
    SystemStatus,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

MODEL_DRIVERS = {'panther': ['front', 'rear'], 'lynx': ['default']}


def default_state(model):
    return {
        'drivers': {
            name: {
                'voltage': 40.0,
                'current': 1.0,
                'temperature': 30.0,
                'heatsink_temperature': 35.0,
            }
            for name in MODEL_DRIVERS[model]
        },
        'platform': {},
        'battery': {
            'voltage': 38.0,
            'current': -1.5,
            'temperature': 25.0,
            'charge': 10.0,
            'percentage': 0.75,
            'power_supply_status': BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,
            'power_supply_health': BatteryState.POWER_SUPPLY_HEALTH_GOOD,
        },
        'charging': {
            'charging': False,
            'current': 0.0,
            'current_battery_1': 0.0,
            'current_battery_2': 0.0,
            'charger_type': ChargingStatus.UNKNOWN,
        },
        'system': {
            'cpu_percent': [10.0, 20.0, 30.0, 40.0],
            'cpu_temp': 50.0,
            'avg_load_percent': 25.0,
            'ram_usage_percent': 40.0,
            'disc_usage_percent': 60.0,
        },
        'io': {'motor_on': True, 'fan': False},
        'e_stop': False,
        'publish': {
            'driver_state': True, 'battery': True, 'charging': True, 'system': True,
            'e_stop': True},
        'flap': [],
    }


def merge(target, patch):
    for key, value in patch.items():
        if value is None:
            target.pop(key, None)
        elif isinstance(value, dict):
            if not isinstance(target.get(key), dict):
                target[key] = {}
            merge(target[key], value)
        else:
            target[key] = value


REQUIRED_DICTS = ('drivers', 'platform', 'battery', 'charging', 'system', 'io', 'publish')


def check_state(state):
    """Raise ValueError when the publisher cannot run on this state."""
    for key in REQUIRED_DICTS:
        if not isinstance(state.get(key), dict):
            raise ValueError("'%s' must stay an object" % key)
    if 'e_stop' not in state:
        raise ValueError("'e_stop' must stay set")
    if not isinstance(state.get('flap', []), list):
        raise ValueError("'flap' must stay a list")


def flapped(state, flips):
    """Return the state with the flap paths set to the boolean of this flip."""
    if not state.get('flap'):
        return state
    state = copy.deepcopy(state)
    for path in state['flap']:
        node = state
        keys = path.split('.')
        for key in keys[:-1]:
            node = node.setdefault(key, {})
        node[keys[-1]] = flips % 2 == 1
    return state


def as_field_type(field_type, value):
    """JSON writes 95.0 as 95; rclpy accepts only a float for a float field."""
    if 'float' not in field_type and 'double' not in field_type:
        return value
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return float(value)
    if isinstance(value, list):
        return [as_field_type(field_type, v) for v in value]
    return value


def fill(msg, values):
    """Copy a dict onto a message, descending into nested messages."""
    types = msg.get_fields_and_field_types()
    for key, value in values.items():
        if isinstance(value, dict):
            fill(getattr(msg, key), value)
        else:
            setattr(msg, key, as_field_type(types.get(key, ''), value))


def build_driver_state(state):
    msg = RobotDriverState()
    fill(msg, state['platform'])
    for name, values in state['drivers'].items():
        named = DriverStateNamed()
        named.name = name
        fill(named.state, values)
        msg.driver_states.append(named)
    return msg


def check_messages(state):
    """Raise ValueError when a message of the publisher cannot be built from this state."""
    try:
        for flips in (1, 2):
            build_driver_state(flapped(state, flips))
        fill(IOState(), state['io'])
        fill(BatteryState(), state['battery'])
        fill(ChargingStatus(), state['charging'])
        fill(SystemStatus(), state['system'])
    except (AttributeError, AssertionError, TypeError, ValueError) as error:
        raise ValueError(
            'the state does not fit the messages: %s: %s' % (type(error).__name__, error))


class VirtualUgv(Node):

    def __init__(self, args):
        super().__init__('virtual_ugv')
        self.state = default_state(args.model)
        self.ctl_dir = args.ctl_dir
        prefix = '/' + args.namespace.strip('/') + '/' if args.namespace.strip('/') else '/'
        keep5 = QoSProfile(depth=5)
        keep10 = QoSProfile(depth=10)
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.driver_pub = self.create_publisher(
            RobotDriverState, prefix + 'hardware/robot_driver_state', keep5)
        self.io_pub = self.create_publisher(IOState, prefix + 'hardware/io_state', latched)
        self.estop_pub = self.create_publisher(Bool, prefix + 'hardware/e_stop', latched)
        self.battery_pub = self.create_publisher(
            BatteryState, prefix + 'battery/battery_status', keep5)
        self.charging_pub = self.create_publisher(
            ChargingStatus, prefix + 'battery/charging_status', keep5)
        self.system_pub = self.create_publisher(SystemStatus, prefix + 'system_status', keep10)
        self.latched_dirty = True
        self.claim = None
        self.flips = 0
        self.create_timer(1.0 / args.rate, self.publish_driver_state)
        self.create_timer(0.1, self.publish_battery)
        self.create_timer(0.2, self.publish_system)
        self.create_timer(0.01, self.poll_ctl)
        if args.state:
            self.apply_patch(args.state, '--state')
        self.get_logger().info('virtual UGV up, model %s, prefix %s' % (args.model, prefix))

    def reject(self, source, error):
        """Leaves the reason next to the patch file, where sim/inject.sh reads it."""
        if not source.endswith('.json'):
            return
        path = os.path.join(self.ctl_dir, source[: -len('.json')] + '.rejected')
        with open(path + '.part', 'w') as f:
            f.write(str(error) + '\n')
        os.replace(path + '.part', path)

    def apply_patch(self, text, source):
        """Merge a JSON patch into the state; refuse a patch the messages cannot be built from."""
        try:
            candidate = copy.deepcopy(self.state)
            merge(candidate, json.loads(text))
            check_state(candidate)
            check_messages(candidate)
        except (ValueError, TypeError) as error:
            self.get_logger().error('refused patch from %s: %s' % (source, error))
            self.reject(source, error)
            return
        self.state = candidate
        self.latched_dirty = True

    def finish_claim(self):
        claimed, name = self.claim
        self.claim = None
        try:
            with open(claimed) as f:
                text = f.read()
            self.apply_patch(text, name)
        finally:
            os.remove(claimed)

    def publish_latched_if_dirty(self):
        if self.latched_dirty:
            self.latched_dirty = False
            self.publish_latched()
            # The latched topics are published: a client can start a late subscriber.
            open(os.path.join(self.ctl_dir, 'latched_published'), 'w').close()

    def poll_ctl(self):
        hold = os.path.join(self.ctl_dir, 'hold')
        held = os.path.join(self.ctl_dir, 'held')
        if self.claim is not None:
            if os.path.exists(hold):
                self.publish_latched_if_dirty()
                return
            os.remove(held)
            self.finish_claim()
        try:
            names = sorted(n for n in os.listdir(self.ctl_dir) if n.endswith('.json'))
        except FileNotFoundError:
            return
        for name in names:
            path = os.path.join(self.ctl_dir, name)
            # The patch is claimed by renaming it. A client withdraws a patch by renaming it
            # too: the rename that comes first decides, and the loser finds the file gone.
            claimed = path[: -len('.json')] + '.claimed'
            try:
                os.rename(path, claimed)
            except FileNotFoundError:
                continue
            self.claim = (claimed, name)
            if os.path.exists(hold):
                open(held, 'w').close()
                self.publish_latched_if_dirty()
                return
            # The outcome (applied, or the .rejected file) is written before the claimed file
            # disappears: a client reads "claimed file gone" as "done".
            self.finish_claim()
        self.publish_latched_if_dirty()

    def publish_latched(self):
        io = IOState()
        fill(io, self.state['io'])
        self.io_pub.publish(io)
        if self.state['publish'].get('e_stop', True):
            self.estop_pub.publish(Bool(data=bool(self.state['e_stop'])))

    def publish_driver_state(self):
        if not self.state['publish'].get('driver_state', True):
            return
        self.flips += 1
        msg = build_driver_state(flapped(self.state, self.flips))
        msg.header.stamp = self.get_clock().now().to_msg()
        self.driver_pub.publish(msg)

    def publish_battery(self):
        stamp = self.get_clock().now().to_msg()
        if self.state['publish'].get('battery', True):
            msg = BatteryState()
            msg.header.stamp = stamp
            fill(msg, self.state['battery'])
            self.battery_pub.publish(msg)
        if self.state['publish'].get('charging', True):
            charging = ChargingStatus()
            charging.header.stamp = stamp
            fill(charging, self.state['charging'])
            self.charging_pub.publish(charging)

    def publish_system(self):
        if not self.state['publish'].get('system', True):
            return
        msg = SystemStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        fill(msg, self.state['system'])
        self.system_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(description='Virtual Husarion UGV topic publisher')
    parser.add_argument('--model', choices=sorted(MODEL_DRIVERS), default='panther')
    parser.add_argument('--rate', type=float, default=20.0, help='robot_driver_state rate in Hz')
    parser.add_argument(
        '--namespace', default='', help="topic namespace, empty = the driver's defaults")
    parser.add_argument(
        '--ctl-dir', default='/tmp/ugv_ctl', help='directory the merge patches are read from')
    parser.add_argument(
        '--state', default='', help='JSON merge patch applied before the first message')
    parser.add_argument('--use-sim-time', action='store_true', help='stamp and time on /clock')
    args = parser.parse_args()
    os.makedirs(args.ctl_dir, exist_ok=True)
    sim_args = ['virtual_ugv', '--ros-args', '-p', 'use_sim_time:=true']
    rclpy.init(args=sim_args if args.use_sim_time else None)
    node = VirtualUgv(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
