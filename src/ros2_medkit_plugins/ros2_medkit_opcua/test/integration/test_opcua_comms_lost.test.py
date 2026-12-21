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

"""
PLC_COMMS_LOST heal decisions against a real fault manager.

Each scenario runs test_alarm_server, fault_manager_node and gateway_node with
the opcua plugin, and reads the fault over HTTP. A real outage raises the fault.

  * pinned stand-in: a gateway that started before its PLC raised the fault
    under the stand-in of its endpoint. After a restart with the PLC up, the
    fault is cleared.
  * foreign stand-in: a fault another endpoint's gateway raised stays.
  * late nameplate: a fault raised under the nameplate id stays while the device
    serves no nameplate, and is cleared when a later read names the device.
  * per_source late PLC: with PLC_COMMS_LOST configured per_source, a fault raised
    under the stand-in id before the PLC came up is cleared after the first
    connect renamed the component to its nameplate id.
  * node map: after a restart, a gateway whose node map names a component_id
    clears the fault raised under that id, and leaves standing a fault an
    earlier bridge on the host (or this one before it got a node map) raised
    under the NodeMap default id or under the endpoint stand-in. A node map
    without a component_id clears the fault raised under the NodeMap default.
  * binding directory: a binding file whose directory cannot be looked up is
    reported, and the plugin stays connected. Once at start, and once on the
    poll thread when a rescan adopts a PLC that came up later.
  * reconnect interval setting: reconnect_interval_ms at both ends of its range is
    used, and a value just outside each end or a non-integer is refused with a
    warning, so the default 5000 ms is used.

Usage: test_opcua_comms_lost.test.py <test_alarm_server>
"""

import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'fixtures' / 'test_alarm_server'))
import alarm_fixture  # noqa: E402

COMMS_LOST = 'PLC_COMMS_LOST'
HELD_BY_OTHERS = f'{COMMS_LOST} is held by sources this bridge did not report under ['
NOTHING_STANDS = f'No {COMMS_LOST} stands - nothing to clear.'
# The connect decision logs exactly one of these three lines (apply_comms_lost_answer).
CLEARED_OWN = f"OPC-UA connection established, clearing this bridge's {COMMS_LOST}"
DECISION_LINES = (NOTHING_STANDS, HELD_BY_OTHERS, CLEARED_OWN)
# Discovery identifies OPC-UA only on this port.
DISCOVERY_PORT = 4840
CONNECT_FAILED = 'OPC-UA connect to '


def time_scale():
    """Return MEDKIT_TEST_TIME_SCALE, the factor the sanitizer jobs apply to wall-clock budgets."""
    try:
        scale = float(os.environ.get('MEDKIT_TEST_TIME_SCALE', '1'))
    except ValueError:
        return 1.0
    return scale if scale >= 1.0 else 1.0


SCALE = time_scale()


def settle(seconds):
    """Sleep a scaled settle window."""
    time.sleep(seconds * SCALE)


def free_port():
    """Return a free TCP port on the loopback."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def find_plugin():
    """Locate libros2_medkit_opcua_plugin.so under AMENT_PREFIX_PATH."""
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if not prefix:
            continue
        for root, _, files in os.walk(prefix):
            if 'libros2_medkit_opcua_plugin.so' in files:
                return os.path.join(root, 'libros2_medkit_opcua_plugin.so')
    return None


def http_json(url, timeout=2):
    """GET <url> and parse JSON, or return None on any failure."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            return json.loads(resp.read().decode())
    except (urllib.error.URLError, OSError, ValueError):
        return None


def wait_log_any(path, needles, deadline):
    """Poll a log file until one of <needles> appears; return it, or None on timeout."""
    end = time.monotonic() + deadline * SCALE
    while time.monotonic() < end:
        try:
            text = Path(path).read_text(errors='replace')
        except OSError:
            text = ''
        for needle in needles:
            if needle in text:
                return needle
        time.sleep(0.2)
    return None


def wait_log(path, needle, deadline, count=1):
    """Poll a log file until <needle> appears <count> times, for a scaled deadline."""
    end = time.monotonic() + deadline * SCALE
    while time.monotonic() < end:
        try:
            if Path(path).read_text(errors='replace').count(needle) >= count:
                return True
        except OSError:
            pass
        time.sleep(0.2)
    return False


class Gateway:
    """One gateway_node process and its HTTP base URL."""

    def __init__(self, proc, port, log):
        self.proc = proc
        self.port = port
        self.log = log
        self.base = f'http://127.0.0.1:{port}/api/v1'


class Run:
    """The processes of one scenario. stop_all() ends every one of them."""

    def __init__(self, workdir, server_bin, plugin, env):
        self.workdir = workdir
        self.server_bin = server_bin
        self.plugin = plugin
        self.env = env
        self.procs = []
        # Logs of fixtures that printed READY. A failed start printed its own.
        self.server_logs = []

    def _start(self, cmd, log_path, env=None):
        # A node killed during its shutdown leaves its Fast DDS files in /dev/shm,
        # so SIGKILL comes only after a scaled grace period.
        proc = alarm_fixture.spawn(cmd, log_path, env=env, name=Path(log_path).stem,
                                   stop_timeout=15 * SCALE)
        self.procs.append(proc)
        return proc

    def stop(self, proc):
        proc.stop()
        self.procs.remove(proc)

    def stop_all(self):
        for proc in reversed(self.procs):
            proc.stop()
        self.procs = []

    def start_server(self, name, *extra, port=None):
        """
        Start the fixture PLC and return (proc, port) once it listens.

        Without port it runs on a newly reserved one. With port it must keep that
        port, and fails when another process took it.
        """
        log = self.workdir / f'{name}_server.log'
        proc, port = alarm_fixture.start_fixture(self.server_bin, log, *extra, port=port,
                                                 deadline=20 * SCALE)
        if proc is None:
            raise AssertionError(f'fixture {name} printed no READY (last port {port})')
        self.procs.append(proc)
        self.server_logs.append(log)
        return proc, port

    def start_fault_manager(self, name, per_source=()):
        """Start fault_manager_node (memory storage); per_source codes: one record per source."""
        log = self.workdir / f'{name}_fault_manager.log'
        args = ['-p', 'storage_type:=memory']
        if per_source:
            codes = self.workdir / f'{name}_fault_thresholds.yaml'
            codes.write_text(''.join(f'{code}:\n  per_source: true\n' for code in per_source))
            args += ['-p', f'fault_thresholds.config_file:={codes}']
        proc = self._start(['ros2', 'run', 'ros2_medkit_fault_manager', 'fault_manager_node',
                            '--ros-args', *args], log, env=self.env)
        # Logged at the end of the constructor, after the services exist.
        if not wait_log(log, 'FaultManager node started (', 30) or proc.returncode is not None:
            raise AssertionError(f'fault_manager_node did not start (rc={proc.returncode}):\n'
                                 + log.read_text(errors='replace'))
        return proc

    def start_gateway(self, name, endpoint=None, poll_ms=200, extra_env=None, reconnect_ms=None,
                      node_map=None):
        """Start gateway_node with the opcua plugin and wait for HTTP."""
        port = free_port()
        params = self.workdir / f'{name}_gateway.yaml'
        lines = [
            'ros2_medkit_gateway:',
            '  ros__parameters:',
            '    server:',
            '      host: "127.0.0.1"',
            f'      port: {port}',
            '    plugins: ["opcua"]',
            f'    plugins.opcua.path: "{self.plugin}"',
            f'    plugins.opcua.poll_interval_ms: {poll_ms}',
            '    plugins.opcua.comms_lost_debounce_ms: 0',
        ]
        if endpoint is not None:
            lines.append(f'    plugins.opcua.endpoint_url: "{endpoint}"')
        if reconnect_ms is not None:
            lines.append(f'    plugins.opcua.reconnect_interval_ms: {reconnect_ms}')
        if node_map is not None:
            lines.append(f'    plugins.opcua.node_map_path: "{node_map}"')
        params.write_text('\n'.join(lines) + '\n')
        env = dict(self.env)
        env.update(extra_env or {})
        log = self.workdir / f'{name}_gateway.log'
        proc = self._start(['ros2', 'run', 'ros2_medkit_gateway', 'gateway_node',
                            '--ros-args', '--params-file', str(params)], log, env=env)
        gateway = Gateway(proc, port, log)
        end = time.monotonic() + 30 * SCALE
        while time.monotonic() < end:
            if http_json(f'{gateway.base}/health') is not None:
                return gateway
            if proc.returncode is not None:
                break
            time.sleep(0.3)
        raise AssertionError(f'gateway {name} never answered /health:\n'
                             + log.read_text(errors='replace')[-4000:])


def tail(gateway):
    """Return the end of a gateway's log."""
    return gateway.log.read_text(errors='replace')[-4000:]


def comms_lost_status(gateway):
    """Return the PLC_COMMS_LOST status the fault manager reports, or None."""
    listing = http_json(f'{gateway.base}/faults?status=all')
    if listing is None:
        return None
    for item in listing.get('items', []):
        if item.get('fault_code') == COMMS_LOST:
            return item.get('status')
    return 'ABSENT'


def wait_status(gateway, wanted, deadline):
    """Poll a scaled deadline until PLC_COMMS_LOST has status <wanted>. Return the last one."""
    end = time.monotonic() + deadline * SCALE
    status = None
    while time.monotonic() < end:
        status = comms_lost_status(gateway)
        if status == wanted:
            return status
        time.sleep(0.3)
    return status


def expect_status(gateway, wanted, deadline, what):
    status = wait_status(gateway, wanted, deadline)
    if status != wanted:
        raise AssertionError(f'{what}: {COMMS_LOST} is {status}, expected {wanted}. '
                             'Gateway log tail:\n' + tail(gateway))


def raise_while_down(run, name, endpoint, node_map=None):
    """Run a gateway against an endpoint nobody serves until it raises PLC_COMMS_LOST."""
    gateway = run.start_gateway(name, endpoint=endpoint, node_map=node_map)
    expect_status(gateway, 'CONFIRMED', 60, f'{name}: the outage was never reported')
    run.stop(gateway.proc)


def scenario_pinned_stand_in(run):
    port = free_port()
    endpoint = f'opc.tcp://127.0.0.1:{port}'
    run.start_fault_manager('pinned')
    raise_while_down(run, 'pinned_before', endpoint)

    # The gateway above was pinned to this port, so the fixture must take it.
    run.start_server('pinned', port=port)
    after = run.start_gateway('pinned_after', endpoint=endpoint)
    expect_status(after, 'CLEARED', 60,
                  'a fault raised under the stand-in of the pinned endpoint '
                  'was not cleared after a restart')


def scenario_foreign_stand_in(run):
    run.start_fault_manager('foreign')
    raise_while_down(run, 'foreign_before', f'opc.tcp://127.0.0.2:{free_port()}')

    _, port = run.start_server('foreign')
    after = run.start_gateway('foreign_after', endpoint=f'opc.tcp://127.0.0.1:{port}')
    if not wait_log(after.log, HELD_BY_OTHERS, 60):
        raise AssertionError('the gateway never decided on the standing fault:\n'
                             + tail(after))
    settle(3)
    expect_status(after, 'CONFIRMED', 1, "a fault another endpoint's gateway raised was cleared")


def scenario_late_nameplate(run):
    run.start_fault_manager('late')
    named, port = run.start_server('late_named')
    endpoint = f'opc.tcp://127.0.0.1:{port}'
    before = run.start_gateway('late_before', endpoint=endpoint)
    if not wait_log(before.log, 'Connected to OPC-UA server', 30):
        raise AssertionError('the first gateway never connected:\n'
                             + tail(before))
    # No fault stands yet, so the connect decision has nothing to report. Wait for the
    # decision itself, then check which of its three lines it logged.
    decided = wait_log_any(before.log, DECISION_LINES, 30)
    if decided is None:
        raise AssertionError('the first gateway never made its connect decision:\n'
                             + tail(before))
    if decided != NOTHING_STANDS:
        raise AssertionError('a connect with no fault standing decided otherwise '
                             f'({decided!r}):\n' + tail(before))
    run.stop(named)
    expect_status(before, 'CONFIRMED', 60, 'the outage of a named device was never reported')
    run.stop(before.proc)

    # The same device reboots, so it keeps its port.
    unnamed, _ = run.start_server('late_unnamed', '--no-nameplate', port=port)
    # Five identity reads at this interval leave room to name the device after the decision.
    after = run.start_gateway('late_after', endpoint=endpoint, poll_ms=int(1500 * SCALE))
    if not wait_log(after.log, HELD_BY_OTHERS, 60):
        raise AssertionError('the gateway never left the nameplate row standing at connect:\n'
                             + tail(after))
    expect_status(after, 'CONFIRMED', 1,
                  'the row was cleared while the device served no nameplate')

    unnamed.write_stdin('nameplate\n')
    expect_status(after, 'CLEARED', 30,
                  'a fault raised under the nameplate id was not cleared '
                  'after the device named itself')


def scenario_per_source_late_plc(run):
    # No node map, so the outage is raised under the stand-in id, and the first connect
    # renames the component to the nameplate id. With per_source the record is owned by
    # the stand-in, so the connect decision must probe and clear that owner.
    run.start_fault_manager('per_source', per_source=(COMMS_LOST,))
    port = free_port()
    gateway = run.start_gateway('per_source', endpoint=f'opc.tcp://127.0.0.1:{port}')
    expect_status(gateway, 'CONFIRMED', 60, 'per_source: the outage was never reported')

    run.start_server('per_source', port=port)
    expect_status(gateway, 'CLEARED', 60,
                  'a per_source fault raised under the stand-in id was not cleared '
                  'after the PLC came up and named itself')


def write_node_map(run, name, component_id=None):
    """
    Write a node map with no nodes.

    Without component_id it reports under the NodeMap default.
    """
    path = run.workdir / f'{name}_nodes.yaml'
    text = 'area_id: plc_area\n'
    if component_id is not None:
        text += f'component_id: {component_id}\n'
    path.write_text(text + 'nodes: []\n')
    return path


def node_mapped_restart(run, name, raised_by_node_map, component_id='plc_a'):
    """
    Raise PLC_COMMS_LOST with a first gateway, then start the PLC and a node-mapped second gateway.

    The second gateway's node map names component_id (None: the NodeMap default). Both run
    on one host against one endpoint, one after the other. Return the second gateway.
    """
    run.start_fault_manager(name)
    port = free_port()
    endpoint = f'opc.tcp://127.0.0.1:{port}'
    raise_while_down(run, f'{name}_before', endpoint, node_map=raised_by_node_map)
    run.start_server(name, port=port)
    return run.start_gateway(f'{name}_after', endpoint=endpoint,
                             node_map=write_node_map(run, f'{name}_after', component_id))


def expect_left_standing(gateway, what):
    if not wait_log(gateway.log, HELD_BY_OTHERS, 60):
        raise AssertionError(
            f'{what}: the gateway never left the fault standing:\n' + tail(gateway))
    settle(3)
    expect_status(gateway, 'CONFIRMED', 1, what)


def scenario_node_map_own_id(run):
    gateway = node_mapped_restart(run, 'own_id', write_node_map(run, 'own_id_before', 'plc_a'))
    expect_status(gateway, 'CLEARED', 60,
                  'a fault raised under the node map component_id was not cleared after a restart')


def scenario_node_map_default_own_id(run):
    gateway = node_mapped_restart(run, 'default_own', write_node_map(run, 'default_own_before'),
                                  component_id=None)
    expect_status(gateway, 'CLEARED', 60,
                  'a node map without component_id did not clear the fault raised under the '
                  'NodeMap default after a restart')


def scenario_node_map_default_id(run):
    gateway = node_mapped_restart(run, 'default_id', write_node_map(run, 'default_id_before'))
    expect_left_standing(gateway, 'a bridge whose node map names plc_a cleared the fault a '
                                  'bridge raised under the NodeMap default id')


def scenario_node_map_stand_in(run):
    gateway = node_mapped_restart(run, 'stand_in', None)
    expect_left_standing(gateway, 'a bridge whose node map names plc_a cleared the fault a '
                                  'config-less bridge raised under the endpoint stand-in')


def start_discovering_gateway(run, name):
    """Start a config-less gateway whose binding file sits under a symlink loop."""
    loop_a = run.workdir / 'loop_a'
    loop_b = run.workdir / 'loop_b'
    loop_a.symlink_to(loop_b)
    loop_b.symlink_to(loop_a)
    binding = loop_a / 'binding'
    gateway = run.start_gateway(name, extra_env={
        'OPCUA_DISCOVERY_ENABLED': '1',
        'OPCUA_DISCOVERY_SUBNETS': '127.0.0.1/32',
        'OPCUA_DISCOVERY_BINDING_FILE': str(binding),
        # Rescan every 2 s while disconnected.
        'OPCUA_DISCOVERY_INTERVAL_S': '2',
    })
    return gateway, binding


def plc_connected(gateway):
    """Return True when some component's x-plc-status reports a live session."""
    listing = http_json(f'{gateway.base}/components') or {}
    for item in listing.get('items', []):
        status = http_json(f"{gateway.base}/components/{item.get('id')}/x-plc-status")
        if status and status.get('connected') is True:
            return True
    return False


def expect_binding_failure_survived(gateway, binding, deadline):
    if not wait_log(gateway.log, f'but could not keep it in {binding}', deadline):
        raise AssertionError('no failed binding write was reported '
                             f'(gateway rc={gateway.proc.returncode}):\n'
                             + tail(gateway))
    settle(3)
    if gateway.proc.returncode is not None or http_json(f'{gateway.base}/health') is None:
        raise AssertionError(f'the gateway did not survive the failed binding write '
                             f'(rc={gateway.proc.returncode}):\n'
                             + tail(gateway))
    if not plc_connected(gateway):
        raise AssertionError('no PLC session is up after the failed binding write:\n'
                             + tail(gateway))


def scenario_binding_directory_at_start(run):
    run.start_server('binding_start', port=DISCOVERY_PORT)
    gateway, binding = start_discovering_gateway(run, 'binding_start')
    expect_binding_failure_survived(gateway, binding, 60)


def scenario_binding_directory_on_reconnect(run):
    # The PLC comes up after the start-up sweep, so a rescan in the reconnect arm adopts it.
    gateway, binding = start_discovering_gateway(run, 'binding_reconnect')
    if not wait_log(gateway.log, 'OPC-UA discovery summary: 0 data server(s)', 30):
        raise AssertionError('the start-up sweep did not come back empty:\n'
                             + tail(gateway))
    run.start_server('binding_reconnect', port=DISCOVERY_PORT)
    expect_binding_failure_survived(gateway, binding, 60)


REFUSED_INTERVAL = ('plugins.opcua.reconnect_interval_ms must be an integer in [100, 60000] '
                    '- keeping 5000 ms')


def scenario_reconnect_interval_setting(run):
    endpoint = f'opc.tcp://127.0.0.1:{free_port()}'
    for value, effective in ((100, 100), (60000, 60000), (99, 5000), (60001, 5000),
                             (250.5, 5000)):
        name = 'interval_' + str(value).replace('.', '_')
        gateway = run.start_gateway(name, endpoint=endpoint, reconnect_ms=value)
        started = f'OPC-UA poller started (mode: poll), first reconnect wait {effective} ms'
        if not wait_log(gateway.log, started, 30):
            raise AssertionError(f'reconnect_interval_ms={value}: the poller did not start with '
                                 f'a {effective} ms wait:\n' + tail(gateway))
        # The value is read before the poller starts, so its warning is already logged.
        warned = REFUSED_INTERVAL in gateway.log.read_text(errors='replace')
        if warned != (effective != value):
            raise AssertionError(f'reconnect_interval_ms={value}: refused warning '
                                 f'{"logged" if warned else "missing"}:\n' + tail(gateway))
        # Four failed connects take 15 s at the default wait and 0.3 s at 100 ms.
        if value == 100 and not wait_log(gateway.log, CONNECT_FAILED, 4, count=4):
            raise AssertionError('the gateway did not retry at 100 ms:\n' + tail(gateway))
        run.stop(gateway.proc)


SCENARIOS = [
    ('pinned stand-in', scenario_pinned_stand_in),
    ('foreign stand-in', scenario_foreign_stand_in),
    ('late nameplate', scenario_late_nameplate),
    ('per_source late PLC', scenario_per_source_late_plc),
    ('binding directory at start', scenario_binding_directory_at_start),
    ('binding directory on reconnect', scenario_binding_directory_on_reconnect),
    ('reconnect interval setting', scenario_reconnect_interval_setting),
    ('node map own id', scenario_node_map_own_id),
    ('node map default own id', scenario_node_map_default_own_id),
    ('node map default id', scenario_node_map_default_id),
    ('node map stand-in', scenario_node_map_stand_in),
]


def main():
    if len(sys.argv) < 2:
        print('usage: test_opcua_comms_lost.test.py <test_alarm_server>', file=sys.stderr)
        return 2
    server_bin = Path(sys.argv[1]).resolve()
    ros_domain_id = os.environ.get('ROS_DOMAIN_ID')
    if not ros_domain_id:
        print('ROS_DOMAIN_ID is not set: run this test through CTest', file=sys.stderr)
        return 1
    if not (server_bin.is_file() and os.access(server_bin, os.X_OK)):
        print(f'fixture missing: {server_bin}', file=sys.stderr)
        return 1
    plugin = find_plugin()
    if plugin is None:
        print('libros2_medkit_opcua_plugin.so not found', file=sys.stderr)
        return 1

    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain_id)
    only = os.environ.get('OPCUA_COMMS_LOST_SCENARIO')
    failures = 0
    for name, scenario in SCENARIOS:
        if only and only != name:
            continue
        workdir = Path(tempfile.mkdtemp(prefix='opcua_comms_lost_'))
        run = Run(workdir, server_bin, plugin, env)
        started = time.monotonic()
        error = None
        try:
            scenario(run)
        except (AssertionError, OSError, subprocess.SubprocessError) as e:
            error = e
        finally:
            run.stop_all()
        elapsed = time.monotonic() - started
        if error is None:
            print(f'  OK {name} ({elapsed:.0f} s)')
        else:
            failures += 1
            print(f'FAIL {name} ({elapsed:.0f} s): {error}', file=sys.stderr)
            for log in run.server_logs:
                print(f'{log.name}:\n' + alarm_fixture.read_log(log), file=sys.stderr)
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
