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

"""A gateway with ``server.port`` 0 serves on the port the kernel picked, and names that port.

Two gateways start with ``server.port`` 0. ``port0_announcer`` listens on every
interface and announces itself over mDNS on a service name of this test alone.
``port0_browser`` discovers it.

1 Each gateway names a port in its ready line, the two ports differ, and each
  gateway answers ``/health`` on its port.
2 The server URL in each gateway's ``/docs`` names its port.
3 The startup summary of each gateway names its port.
4 The browser finds the announcer over mDNS at the announcer's port and reads it.
"""

import os
import re
import time
import unittest
from urllib.parse import urlparse

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

ANNOUNCER = 'port0_announcer'
BROWSER = 'port0_browser'
SERVICE = f'_medkit-port0-{os.getpid()}._tcp.local'
READY = re.compile(r'Medkit Gateway ready on HTTPS?://\S+?:(\d+)')
SUMMARY = re.compile(r'Discovery summary: .* REST API: \S+?:(\d+)\s')


def generate_test_description():
    aggregation = {
        'aggregation.enabled': True,
        'aggregation.mdns_service': SERVICE,
    }
    announcer = create_gateway_node(
        name=ANNOUNCER,
        port=0,
        extra_params={
            **aggregation,
            # A discovered peer's URL is the source address of its answer.
            # A loopback one is refused.
            'server.host': '0.0.0.0',
            'server.allow_unauthenticated_remote': True,
            'aggregation.announce': True,
            'aggregation.discover': False,
            'aggregation.mdns_name': ANNOUNCER,
        },
    )
    browser = create_gateway_node(
        name=BROWSER,
        port=0,
        extra_params={
            **aggregation,
            'aggregation.announce': False,
            'aggregation.discover': True,
            'aggregation.mdns_name': BROWSER,
        },
    )
    return (
        LaunchDescription([announcer, browser, launch_testing.actions.ReadyToTest()]),
        {'announcer': announcer, 'browser': browser},
    )


def _poll(predicate, timeout=DISCOVERY_TIMEOUT):
    deadline = time.monotonic() + timeout
    while True:
        try:
            value = predicate()
        except (requests.exceptions.RequestException, ValueError):
            value = None
        if value is not None or time.monotonic() >= deadline:
            return value
        time.sleep(DISCOVERY_INTERVAL)


def _output(proc_output, process):
    """Return what ``process`` printed so far: empty before it starts or prints."""
    if process.process_details is None:
        return ''
    try:
        chunks = proc_output[process]
    except KeyError:
        return ''
    return ''.join(chunk.text.decode(errors='replace') for chunk in chunks)


def _logged_port(proc_output, process, pattern):
    """Return the port in the first line of ``process`` that matches ``pattern``, or None."""
    match = pattern.search(_output(proc_output, process))
    return int(match.group(1)) if match else None


def _base_url(port):
    return f'http://127.0.0.1:{port}{API_BASE_PATH}'


class TestServerPortZero(unittest.TestCase):
    """Runs in name order: the first case reads the ports the others use."""

    ports = {}

    def _ports(self):
        self.assertEqual(set(self.ports), {ANNOUNCER, BROWSER}, 'the ports were never read')
        return self.ports

    def test_1_each_gateway_serves_on_the_port_it_reports(self, proc_output, announcer, browser):
        for name, process in ((ANNOUNCER, announcer), (BROWSER, browser)):
            port = _poll(lambda p=process: _logged_port(proc_output, p, READY))
            self.assertIsNotNone(
                port, f'{name} logged no ready line:\n{_output(proc_output, process)[-3000:]}')
            self.assertNotEqual(port, 0, f'{name} names port 0')
            status = _poll(
                lambda p=port: requests.get(f'{_base_url(p)}/health', timeout=5).status_code)
            self.assertEqual(status, 200, f'{name} does not answer /health on port {port}')
            type(self).ports[name] = port
        self.assertNotEqual(self.ports[ANNOUNCER], self.ports[BROWSER], self.ports)

    def test_2_docs_name_the_bound_port(self):
        for name, port in self._ports().items():
            docs = _poll(lambda p=port: requests.get(f'{_base_url(p)}/docs', timeout=5).json())
            if docs is None:
                self.fail(f'{name} serves no /docs on port {port}')
            url = docs['servers'][0]['url']
            self.assertEqual(urlparse(url).port, port, f'{name} documents {url}')

    def test_3_startup_summary_names_the_bound_port(self, proc_output, announcer, browser):
        ports = self._ports()
        for name, process in ((ANNOUNCER, announcer), (BROWSER, browser)):
            summary_port = _poll(lambda p=process: _logged_port(proc_output, p, SUMMARY))
            self.assertEqual(summary_port, ports[name],
                             f'{name} startup summary:\n{_output(proc_output, process)[-3000:]}')

    def test_4_mdns_announces_the_bound_port(self, proc_output, browser):
        ports = self._ports()

        def announcer_peer():
            r = requests.get(f'{_base_url(ports[BROWSER])}/health', timeout=5)
            for peer in r.json().get('peers', []):
                if peer.get('name') == ANNOUNCER and peer.get('status') == 'online':
                    return peer
            return None

        peer = _poll(announcer_peer)
        if peer is None:
            self.fail(f'{BROWSER} never read {ANNOUNCER} online in its /health peers:\n'
                      f'{_output(proc_output, browser)[-3000:]}')
        self.assertEqual(urlparse(peer['url']).port, ports[ANNOUNCER], peer)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with code {info.returncode}')
