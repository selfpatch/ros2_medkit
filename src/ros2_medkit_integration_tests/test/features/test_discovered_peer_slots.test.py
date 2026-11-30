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

"""The names of peers found over mDNS that a gateway remembers are bounded.

The test is a host on the LAN: it sends mDNS answers that announce peers and
say goodbye to them. A discovered peer's URL is the source address of its
answer and the port of its SRV record, so two real gateways, ``early_peer`` and
``late_peer``, are announced on their own ports. Both declare the App
``camera``: the peer earlier in the peer order serves it as ``camera``. Every
other name points at a port nothing listens on.

Five gateways browse, each with ``aggregation.max_discovered_peers`` 3 except
``slots_default``:

- ``slots_min`` sets ``aggregation.max_discovered_peer_slots`` to 3, its
  minimum (``max_discovered_peers``).
- ``slots_below`` sets it to 1, below the minimum: clamped to 3, with a warning.
  It gets the same answers as ``slots_min`` and must keep the same slots.
- ``slots_default`` leaves both keys at their defaults (50 and 1000) and
  browses a service name of its own.
- ``slots_max`` sets it to 100000, its maximum, and ``slots_above`` to 100001:
  clamped to 100000, with a warning. Both browse a service name nobody answers.

1 Each gateway reports the slot limit it runs with.
2 On the two limit-3 gateways: ``early_peer``, then two fresh names, then a
  stream of fresh names past the limit, which leaves the memory of the gateway
  where it was. ``late_peer`` comes; ``early_peer`` comes back before it in the
  peer order with ``camera``. The first fresh name keeps its slot; the second
  lost it.
3 On ``slots_default``: a thousand names fill the slots. The next name takes the
  slot of the thousandth; the 999th keeps its own.
"""

import os
import socket
import struct
import tempfile
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_TIMEOUT,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

MIN_PORT = get_test_port(0)
BELOW_PORT = get_test_port(1)
DEFAULT_PORT = get_test_port(2)
EARLY_PORT = get_test_port(3)
LATE_PORT = get_test_port(4)
MAX_PORT = get_test_port(5)
ABOVE_PORT = get_test_port(6)
SMALL_URLS = [f'http://localhost:{port}{API_BASE_PATH}' for port in (MIN_PORT, BELOW_PORT)]
DEFAULT_URL = f'http://localhost:{DEFAULT_PORT}{API_BASE_PATH}'
SERVICE = f'_medkit-slots-{os.getpid()}._tcp.local'
DEFAULT_SERVICE = f'_medkit-slots-default-{os.getpid()}._tcp.local'
QUIET_SERVICE = f'_medkit-slots-quiet-{os.getpid()}._tcp.local'
# Not a gateway's port: an answer naming a local address and the port of the gateway that
# receives it is refused as a spoof.
DEAD_PORT = 40000
EARLY = 'early_peer'
LATE = 'late_peer'
CAMERA = 'camera'
MAX_PEERS = 3
DEFAULT_SLOTS = 1000
MAX_SLOTS = 100000
DEFAULT_MAX_PEERS = 50
NAME_LENGTH = 63
WARM_UP = 1000
CYCLES = 3000
BATCH = 200
DATAGRAM_LIMIT = 1400
# Held per fresh-name cycle while every name was kept: 163 B with 63-character names.
HELD_PER_CYCLE_LIMIT = 32.0
MARKERS = ('marker_a', 'marker_b')


def _manifest(component_id):
    fd, path = tempfile.mkstemp(prefix=f'medkit_peer_slots_{component_id}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as handle:
        handle.write(
            'manifest_version: "1.0"\n'
            'metadata:\n'
            f'  name: {component_id}\n'
            '  version: "1.0.0"\n'
            'config:\n'
            '  unmanifested_nodes: ignore\n'
            'components:\n'
            f'  - id: {component_id}\n'
            f'    name: {component_id}\n'
            'apps:\n'
            f'  - id: {CAMERA}\n'
            f'    name: {CAMERA}\n')
    return path


def _browsing(name, port, service, extra=None):
    return create_gateway_node(
        name=name,
        port=port,
        extra_params={
            'aggregation.enabled': True,
            'aggregation.announce': False,
            'aggregation.discover': True,
            'aggregation.mdns_service': service,
            'aggregation.mdns_name': name,
            **(extra or {}),
        },
    )


def _declaring(name, port):
    return create_gateway_node(
        name=name,
        port=port,
        extra_env={'ROS_DOMAIN_ID': str(get_test_domain_id(1))},
        extra_params={
            'discovery.mode': 'manifest_only',
            'discovery.manifest_path': _manifest(f'{name}_ecu'),
            'discovery.manifest_strict_validation': False,
            'server.host': '0.0.0.0',
            'server.allow_unauthenticated_remote': True,
        },
    )


def generate_test_description():
    slots_min = _browsing('slots_min', MIN_PORT, SERVICE, {
        'aggregation.max_discovered_peers': MAX_PEERS,
        'aggregation.max_discovered_peer_slots': MAX_PEERS,
    })
    slots_below = _browsing('slots_below', BELOW_PORT, SERVICE, {
        'aggregation.max_discovered_peers': MAX_PEERS,
        'aggregation.max_discovered_peer_slots': 1,
    })
    slots_default = _browsing('slots_default', DEFAULT_PORT, DEFAULT_SERVICE)
    slots_max = _browsing('slots_max', MAX_PORT, QUIET_SERVICE, {
        'aggregation.max_discovered_peers': MAX_PEERS,
        'aggregation.max_discovered_peer_slots': MAX_SLOTS,
    })
    slots_above = _browsing('slots_above', ABOVE_PORT, QUIET_SERVICE, {
        'aggregation.max_discovered_peers': MAX_PEERS,
        'aggregation.max_discovered_peer_slots': MAX_SLOTS + 1,
    })
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(get_test_domain_id(0))),
            slots_min,
            slots_below,
            slots_default,
            slots_max,
            slots_above,
            _declaring(EARLY, EARLY_PORT),
            _declaring(LATE, LATE_PORT),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'slots_min': slots_min, 'slots_below': slots_below, 'slots_default': slots_default,
         'slots_max': slots_max, 'slots_above': slots_above},
    )


def _labels(name):
    out = bytearray()
    for label in name.split('.'):
        if label:
            raw = label.encode('ascii')
            out += bytes([len(raw)]) + raw
    return bytes(out) + b'\x00'


TARGET_WIRE = _labels('sender.local')


def _srv(service, label, ttl, port=DEAD_PORT):
    rdata = struct.pack('!HHH', 0, 0, port) + TARGET_WIRE
    return (bytes([len(label)]) + label.encode('ascii') + _labels(service)
            + struct.pack('!HHIH', 33, 1, ttl, len(rdata)) + rdata)


def _datagrams(records):
    packets, current, size = [], [], 12
    for record in records:
        if current and size + len(record) > DATAGRAM_LIMIT:
            packets.append(current)
            current, size = [], 12
        current.append(record)
        size += len(record)
    if current:
        packets.append(current)
    return [struct.pack('!HHHHHH', 0, 0x8400, 0, len(p), 0, 0) + b''.join(p) for p in packets]


def _name(index):
    digits = str(index)
    return 'p' + '0' * (NAME_LENGTH - 1 - len(digits)) + digits


def _peers(url):
    """Return the peers ``url`` lists, in its peer order, as (name, status) pairs."""
    try:
        r = requests.get(f'{url}/health', timeout=5)
    except requests.exceptions.RequestException:
        return None
    if r.status_code != 200:
        return None
    return [(p.get('name'), p.get('status')) for p in r.json().get('peers', [])]


def _names(url):
    peers = _peers(url)
    return None if peers is None else [name for name, _status in peers]


def _apps(url):
    """Return the Apps ``url`` serves: id -> the source it reports."""
    try:
        r = requests.get(f'{url}/apps', timeout=5)
    except requests.exceptions.RequestException:
        return {}
    if r.status_code != 200:
        return {}
    return {item.get('id'): item.get('x-medkit', {}).get('source')
            for item in r.json().get('items', [])}


def _rss_anon_kib(pid):
    with open(f'/proc/{pid}/status', encoding='ascii') as status:
        for line in status:
            if line.startswith('RssAnon:'):
                return int(line.split()[1])
    raise AssertionError(f'no RssAnon in /proc/{pid}/status')


def _wait(predicate, what, state=lambda: '', timeout=DISCOVERY_TIMEOUT):
    """Poll ``predicate`` until it holds. On a timeout, ``state()`` says what was seen last."""
    deadline = time.monotonic() + timeout
    while True:
        value = predicate()
        if value:
            return value
        if time.monotonic() >= deadline:
            raise AssertionError(f'timed out waiting for {what}: {state()}')
        time.sleep(0.01)


def _small_state():
    return {url: _peers(url) for url in SMALL_URLS}


class TestDiscoveredPeerSlots(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        cls.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
        cls.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        cls.marker = None
        cls.batches = 0
        for url in [*SMALL_URLS, DEFAULT_URL]:
            _wait(lambda url=url: _peers(url) is not None, f'{url}/health')

    @classmethod
    def tearDownClass(cls):
        cls.sock.close()

    def _send(self, service, records):
        for packet in _datagrams(records):
            type(self).sock.sendto(packet, ('224.0.0.251', 5353))

    def _announce(self, name, port=DEAD_PORT, service=SERVICE):
        self._send(service, [_srv(service, name, 120, port)])

    def _goodbye(self, name, port=DEAD_PORT, service=SERVICE):
        self._send(service, [_srv(service, name, 0, port)])

    def _small(self, expected, what):
        """Wait until both limit-3 gateways list exactly ``expected``, in that order."""
        _wait(lambda: all(_names(url) == expected for url in SMALL_URLS), what, _small_state)

    def _flood(self, first, count):
        """Announce and say goodbye to ``count`` fresh names from index ``first``.

        Each batch ends with a marker's announcement and the next starts with
        its goodbye, so a batch is processed once both gateways list exactly
        the new marker.
        """
        cls = type(self)
        for start in range(first, first + count, BATCH):
            old = cls.marker
            new = MARKERS[cls.batches % 2]
            records = [_srv(SERVICE, old, 0)] if old else []
            for index in range(start, min(start + BATCH, first + count)):
                records += [_srv(SERVICE, _name(index), 120), _srv(SERVICE, _name(index), 0)]
            records.append(_srv(SERVICE, new, 120))
            self._send(SERVICE, records)
            self._small([new], f'batch {cls.batches} ending with {new}')
            cls.marker = new
            cls.batches += 1

    def test_1_each_gateway_reports_its_slot_limit(
            self, proc_output, slots_min, slots_below, slots_default, slots_max, slots_above):
        limit_3 = f'max_discovered_peers={MAX_PEERS}, max_discovered_peer_slots={MAX_PEERS},'
        proc_output.assertWaitFor(limit_3, process=slots_min, timeout=60)
        clamped = f'aggregation.max_discovered_peer_slots 1 clamped to {MAX_PEERS}'
        proc_output.assertWaitFor(clamped, process=slots_below, timeout=60)
        proc_output.assertWaitFor(limit_3, process=slots_below, timeout=60)
        proc_output.assertWaitFor(
            f'max_discovered_peers={DEFAULT_MAX_PEERS}, '
            f'max_discovered_peer_slots={DEFAULT_SLOTS},',
            process=slots_default, timeout=60)
        limit_max = f'max_discovered_peers={MAX_PEERS}, max_discovered_peer_slots={MAX_SLOTS},'
        proc_output.assertWaitFor(limit_max, process=slots_max, timeout=60)
        above = f'aggregation.max_discovered_peer_slots {MAX_SLOTS + 1} clamped to {MAX_SLOTS}'
        proc_output.assertWaitFor(above, process=slots_above, timeout=60)
        proc_output.assertWaitFor(limit_max, process=slots_above, timeout=60)
        for process in (slots_min, slots_default, slots_max):
            text = ''.join(chunk.text.decode(errors='replace') for chunk in proc_output[process])
            self.assertNotIn('aggregation.max_discovered_peer_slots ', text)

    def test_2_an_early_peer_keeps_its_slot_and_id_past_the_limit(self, slots_min):
        self._announce(EARLY, EARLY_PORT)
        for url in SMALL_URLS:
            _wait(lambda url=url: _apps(url).get(CAMERA) == f'peer:{EARLY}',
                  f'{CAMERA} from {EARLY} on {url}', lambda url=url: _apps(url))
        self._goodbye(EARLY, EARLY_PORT)
        self._small([], f'goodbye of {EARLY}')
        for name in ('fresh_1', 'fresh_2'):
            self._announce(name)
            self._small([name], f'{name} listed')
            self._goodbye(name)
            self._small([], f'goodbye of {name}')

        pid = slots_min.process_details['pid']
        self._flood(0, WARM_UP)
        before = _rss_anon_kib(pid)
        self._flood(WARM_UP, CYCLES)
        after = _rss_anon_kib(pid)
        held = (after - before) * 1024.0 / CYCLES
        print(f'{held:.1f} B per fresh name held (RssAnon {before} -> {after} KiB)')
        self.assertLess(held, HELD_PER_CYCLE_LIMIT,
                        f'{held:.1f} B per fresh name held (RssAnon {before} -> {after} KiB)')
        self._goodbye(type(self).marker)
        self._small([], 'goodbye of the last marker')

        self._announce(LATE, LATE_PORT)
        for url in SMALL_URLS:
            _wait(lambda url=url: _apps(url).get(CAMERA) == f'peer:{LATE}',
                  f'{CAMERA} from {LATE} on {url}', lambda url=url: _apps(url))
        self._announce(EARLY, EARLY_PORT)
        for url in SMALL_URLS:
            _wait(lambda url=url: (_peers(url) == [(EARLY, 'online'), (LATE, 'online')]
                                   and _apps(url).get(CAMERA) == f'peer:{EARLY}'
                                   and _apps(url).get(f'{LATE}__{CAMERA}') == f'peer:{LATE}'),
                  f'{CAMERA} back with {EARLY}, ahead of {LATE}, on {url}',
                  lambda url=url: f'peers={_peers(url)} apps={_apps(url)}')

        self._announce('fresh_1')
        self._small([EARLY, 'fresh_1', LATE], 'fresh_1 back in its slot')
        self._goodbye('fresh_1')
        self._small([EARLY, LATE], 'goodbye of fresh_1')
        self._announce('fresh_2')
        self._small([EARLY, LATE, 'fresh_2'], 'fresh_2 in a new slot, after the peers listed now')
        self._goodbye('fresh_2')

    def test_3_the_default_limit_holds_a_thousand_names(self):
        names = [f'default_{index}' for index in range(1, DEFAULT_SLOTS + 1)]

        def listed():
            return _names(DEFAULT_URL)

        for start in range(0, DEFAULT_SLOTS, DEFAULT_MAX_PEERS):
            batch = names[start:start + DEFAULT_MAX_PEERS]
            self._send(DEFAULT_SERVICE, [_srv(DEFAULT_SERVICE, name, 120) for name in batch])
            _wait(lambda batch=batch: listed() == batch,
                  f'{batch[0]} to {batch[-1]} listed', listed)
            self._send(DEFAULT_SERVICE, [_srv(DEFAULT_SERVICE, name, 0) for name in batch])
            _wait(lambda: listed() == [], f'goodbye of {batch[0]} to {batch[-1]}', listed)
        self._announce('default_next', service=DEFAULT_SERVICE)
        _wait(lambda: listed() == ['default_next'], 'default_next listed', listed)
        kept, lost = names[-2], names[-1]
        self._announce(kept, service=DEFAULT_SERVICE)
        _wait(lambda: listed() == [kept, 'default_next'], f'{kept} in its slot', listed)
        self._goodbye(kept, service=DEFAULT_SERVICE)
        _wait(lambda: listed() == ['default_next'], f'goodbye of {kept}', listed)
        self._announce(lost, service=DEFAULT_SERVICE)
        _wait(lambda: listed() == ['default_next', lost],
              f'{lost} in a new slot, after default_next', listed)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
