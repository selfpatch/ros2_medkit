#!/usr/bin/env python3
# Copyright 2026 selfpatch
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

"""Only the gateway serving the app lacks C++ introspection for example_interfaces."""

import os
from pathlib import Path
import tempfile
import unittest

from ament_index_python.packages import get_package_prefix
from example_interfaces.action import Fibonacci
from example_interfaces.msg import String
from example_interfaces.srv import AddTwoInts
from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.action import ActionServer
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES, API_BASE_PATH, DEFAULT_PORT, get_test_domain_id, get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node
from ros2_medkit_test_utils.ros_graph import wait_until
from std_msgs.msg import Int32
from std_srvs.srv import Trigger

# Capture the owner's domain before launch applies the aggregator's environment.
# On Humble the process environment can still point at that second domain.
OWNER_DOMAIN = get_test_domain_id(0)


def generate_test_description():
    # The owner sees a registered package with all its transport libraries
    # but no C++ introspection. Mask the underlay copy on the loader path too.
    shadow = tempfile.TemporaryDirectory()
    prefix = Path(shadow.name)
    marker = prefix / 'share/ament_index/resource_index/packages/example_interfaces'
    marker.parent.mkdir(parents=True)
    marker.touch()
    (prefix / 'lib').mkdir()
    missing = 'libexample_interfaces__rosidl_typesupport_introspection_cpp.so'
    installed = Path(get_package_prefix('example_interfaces')) / 'lib'
    for library in installed.glob('libexample_interfaces__*.so'):
        if library.name != missing:
            (prefix / 'lib' / library.name).symlink_to(library)
    (prefix / missing).touch()
    owner = create_gateway_node(extra_env={
        'AMENT_PREFIX_PATH': os.pathsep.join([shadow.name, os.environ['AMENT_PREFIX_PATH']]),
        'LD_LIBRARY_PATH': os.pathsep.join([shadow.name, os.environ['LD_LIBRARY_PATH']]),
    })
    aggregator = create_gateway_node(
        name='aggregator', port=get_test_port(1),
        extra_env={'ROS_DOMAIN_ID': str(get_test_domain_id(1))},
        extra_params={
            'aggregation.enabled': True,
            'aggregation.discover': False,
            'aggregation.announce': False,
            'aggregation.peer_names': ['owner'],
            'aggregation.peer_urls': [f'http://localhost:{DEFAULT_PORT}'],
        })
    return (
        LaunchDescription([owner, aggregator, launch_testing.actions.ReadyToTest()]),
        {'shadow': shadow},
    )


def _listed_topics(base):
    try:
        items = requests.get(f'{base}/data', timeout=5).json().get('items', [])
    except requests.RequestException:
        return None
    ids = {item['id'] for item in items}
    return ids if {'/idle', '/writable'}.issubset(ids) else None


class TestMissingTypes(unittest.TestCase):

    def _wait_for_component(self, port, *, advertised, operations):
        """Check the same runtime component locally and after the two gateways merge it."""
        origin = f'http://localhost:{port}'
        last = None

        def matches():
            nonlocal last
            try:
                app = requests.get(f'{origin}{API_BASE_PATH}/apps/type_probe', timeout=5).json()
                if 'is-located-on' not in app:
                    return False
                url = origin + app['is-located-on']
                detail = requests.get(url, timeout=5).json()
                result = requests.get(f'{url}/operations', timeout=5)
                result.raise_for_status()
                names = {op['id'] for op in result.json()['items']}
            except requests.RequestException:
                return False

            contributors = detail.get('x-medkit', {}).get('contributors', [])
            merged = {'local', 'peer:owner'}.issubset(contributors)
            last = (app.get('operations'), detail.get('operations'), names, contributors)
            for entity, path in ((app, f'{API_BASE_PATH}/apps/type_probe'),
                                 (detail, app['is-located-on'])):
                if 'capabilities' not in entity:
                    return False
                links = [cap.get('href') for cap in entity['capabilities']
                         if cap['name'] == 'operations']
                expected = f'{path}/operations'
                if advertised:
                    if entity.get('operations') != expected or links != [expected]:
                        return False
                elif 'operations' in entity or links:
                    return False
            return (port == DEFAULT_PORT or merged) and names == operations

        self.assertTrue(
            wait_until(matches, timeout=60.0, interval=0.2),
            f'{origin} expected {operations}, advertised={advertised}, got {last}')

    def _wait_for_missing_type(self, url, interface):
        # Either operation alone hides the collection. Wait until discovery
        # distinguishes this particular operation from an unknown URL.
        def discovered():
            result = requests.get(url, timeout=5)
            self.assertEqual(result.status_code, 404, result.text)
            error = result.json()
            if error.get('vendor_code') != 'x-medkit-ros2-type-introspection-failed':
                return False
            self.assertEqual(error['parameters']['type'], f'example_interfaces/{interface}')
            return True

        wait_until(discovered, timeout=60.0, interval=0.2,
                   message=f'{url} did not report the missing {interface} type')

    def test_owner_and_aggregator(self):
        """Neither an idle response nor a gateway fault describes an uninstalled type."""
        rclpy.init(domain_id=OWNER_DOMAIN)
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('type_probe')
        self.addCleanup(node.destroy_node)
        node.create_publisher(String, '/reading', 1)
        node.create_subscription(String, '/no_publisher', lambda msg: None, 1)
        node.create_publisher(Int32, '/idle', 1)
        received = []
        node.create_subscription(
            Int32, '/writable', lambda msg: received.append(msg.data), 10)

        def delivered(value):
            rclpy.spin_once(node, timeout_sec=0.0)
            return value in received

        # A collection with no operations yet should still have a link.
        for port in (DEFAULT_PORT, get_test_port(1)):
            self._wait_for_component(port, advertised=True, operations=set())
        unsupported = node.create_service(AddTwoInts, '/sum_parts', lambda req, res: res)
        action = ActionServer(node, Fibonacci, '/sequence', lambda goal: Fibonacci.Result())
        self.addCleanup(action.destroy)

        for port in (DEFAULT_PORT, get_test_port(1)):
            base = f'http://localhost:{port}{API_BASE_PATH}/apps/type_probe'
            self._wait_for_component(port, advertised=False, operations=set())
            component = requests.get(base, timeout=5).json()['is-located-on']
            for url in (base, f'http://localhost:{port}{component}'):
                self._wait_for_missing_type(f'{url}/operations/sum_parts', 'srv/AddTwoInts')
                self._wait_for_missing_type(f'{url}/operations/sequence', 'action/Fibonacci')
                expected_docs = (('sum_parts', 404), ('sequence', 404), ('never_declared', 200))
                for item, status in expected_docs:
                    doc = requests.get(f'{url}/operations/{item}/docs', timeout=5)
                    self.assertEqual(doc.status_code, status, doc.text)
            ids = wait_until(
                lambda: _listed_topics(base), timeout=60.0, interval=0.2,
                message=f'{base} never listed the supported topics')
            self.assertTrue(ids.isdisjoint({'/reading', '/no_publisher'}), ids)
            operations = requests.get(f'{base}/operations', timeout=5)
            self.assertEqual(operations.status_code, 200, operations.text)
            names = {op['id'] for op in operations.json()['items']}
            self.assertTrue(names.isdisjoint({'sum_parts', 'sequence'}), names)

            idle = requests.get(f'{base}/data/%2Fidle', timeout=10)
            self.assertEqual(idle.status_code, 200, idle.text)
            meta = idle.json()['x-medkit']
            self.assertEqual(meta['status'], 'metadata_only')
            self.assertTrue(meta['type_info']['schema'])
            self.assertEqual(meta['type_info']['default_value'], {'data': 0})

            for method, path, interface in (
                ('GET', 'data/%2Freading', 'msg/String'),
                ('GET', 'data/%2Fno_publisher', 'msg/String'),
                ('PUT', 'data/%2Fno_publisher', 'msg/String'),
                ('POST', 'operations/sum_parts/executions', 'srv/AddTwoInts'),
                ('POST', 'operations/sequence/executions', 'action/Fibonacci'),
            ):
                url = f'{base}/{path}'
                body = {} if method == 'POST' else None
                if method == 'PUT':
                    body = {'type': f'example_interfaces/{interface}', 'data': {'data': 'probe'}}
                response = requests.request(method, url, json=body, timeout=10)
                self.assertEqual(response.status_code, 404, (method, url, response.text))
                error = response.json()
                self.assertEqual(error['vendor_code'], 'x-medkit-ros2-type-introspection-failed')
                self.assertEqual(error['parameters']['type'], f'example_interfaces/{interface}')

            for path, invalid in (
                ('data/%2Fwritable', 'bad-package/msg/String'),
                ('data/%2Fwritable', 'std_msgs/msg/Bad-Type'),
                ('operations/sum_parts/executions', 'std_msgs/msg/String'),
                ('operations/sequence/executions', 'std_srvs/srv/Trigger'),
                ('operations/sequence/executions', 'bad-package/action/Fibonacci'),
            ):
                body = {'type': invalid}
                if path.startswith('data/'):
                    body['data'] = {'data': 42}
                method = 'PUT' if 'data' in body else 'POST'
                result = requests.request(method, f'{base}/{path}', json=body, timeout=5)
                self.assertEqual(result.status_code, 400, (method, path, result.text))
                self.assertEqual(result.json()['error_code'], 'invalid-parameter')

            # A volatile first publication can precede DDS matching. Create
            # the writer before checking delivery on the owner's graph.
            writable = f'{base}/data/%2Fwritable'
            if port == DEFAULT_PORT:
                warmup = requests.put(
                    writable, json={'type': 'std_msgs/msg/Int32', 'data': {'data': 0}}, timeout=10)
                self.assertEqual(warmup.status_code, 200, warmup.text)
            wait_until(lambda: bool(node.get_publishers_info_by_topic('/writable')),
                       timeout=10.0, interval=0.05,
                       message='Owner did not discover the write publisher')
            value = 42 if port == DEFAULT_PORT else 73
            write = requests.put(
                writable, json={'type': 'std_msgs/msg/Int32', 'data': {'data': value}}, timeout=10)
            self.assertEqual(write.status_code, 200, write.text)
            self.assertEqual(write.json()['data'], {'data': value})
            wait_until(lambda expected=value: delivered(expected), timeout=10.0, interval=0.05,
                       message=f'Owner did not receive {value} from {writable}')

        # A supported sibling restores the link at the next discovery refresh.
        node.create_service(Trigger, '/working', lambda req, res: res)
        for port in (DEFAULT_PORT, get_test_port(1)):
            self._wait_for_component(port, advertised=True, operations={'working'})

        # The hidden service still makes the short name ambiguous. The peer
        # discovers only the supported sibling, but must keep its full ID.
        node.create_service(Trigger, '/supported/sum_parts', lambda req, res: res)
        app_path = f'{API_BASE_PATH}/apps/type_probe'
        for port in (DEFAULT_PORT, get_test_port(1)):
            self._wait_for_component(
                port, advertised=True, operations={'working', 'type_probe:supported/sum_parts'})
            origin = f'http://localhost:{port}'
            app = requests.get(origin + app_path, timeout=5).json()
            for path, item_id in ((app_path, 'supported/sum_parts'),
                                  (app['is-located-on'], 'type_probe:supported/sum_parts')):
                if port == DEFAULT_PORT:
                    detail = requests.get(
                        origin + path, headers={'X-Medkit-No-Fan-Out': '1'},
                        params={'x-medkit-operation-docs': 'true'}, timeout=5).json()
                    descriptions = detail['x-medkit']['operation_descriptions']
                    self.assertEqual({item['id'] for item in descriptions}, {'working', item_id})
                operations = origin + path + '/operations'
                prefix = path[len(API_BASE_PATH):] + '/operations/'

                # The forwarded list can already see the service before
                # the aggregator's next discovery snapshot includes it.
                def documented(url=operations, expected=prefix + item_id,
                               bare=prefix + 'sum_parts'):
                    paths = requests.get(url + '/docs', timeout=5).json()['paths']
                    self.assertNotIn(bare, paths)
                    return expected in paths

                wait_until(documented, timeout=60.0, interval=0.2,
                           message=f'{operations}/docs did not expose {item_id}')
                result = requests.get(operations + '/' + item_id.replace('/', '%2F'), timeout=5)
                self.assertEqual(result.status_code, 200, result.text)
                item_docs = requests.get(result.url + '/docs', timeout=5)
                self.assertEqual(item_docs.status_code, 200, item_docs.text)
                self.assertIn(prefix + item_id, item_docs.json()['paths'])
                stale = requests.get(operations + '/sum_parts/docs', timeout=5)
                self.assertEqual(stale.status_code, 404, stale.text)
                # The owner omitted this action entirely, while working
                # siblings keep the collection alive on both gateways.
                hidden = requests.get(operations + '/sequence/docs', timeout=5)
                self.assertEqual(hidden.status_code, 404, hidden.text)
                unknown = requests.get(operations + '/never_declared/docs', timeout=5)
                self.assertEqual(unknown.status_code, 200, unknown.text)

        # Two supported siblings must both be documented, including paths
        # deeper than the entity hierarchy limit.
        deep = 'a/b/c/d/e/f/g/sum_parts'
        sibling = node.create_service(Trigger, '/' + deep, lambda req, res: res)
        for port in (DEFAULT_PORT, get_test_port(1)):
            self._wait_for_component(
                port, advertised=True,
                operations={'working', 'type_probe:supported/sum_parts', 'type_probe:' + deep})
            origin = f'http://localhost:{port}'
            component = requests.get(origin + app_path, timeout=5).json()['is-located-on']
            for path, prefix in ((app_path, ''), (component, 'type_probe:')):
                url = origin + path + '/operations'
                keys = requests.get(url + '/docs', timeout=5).json()['paths']
                for item in (prefix + deep, prefix + 'supported/sum_parts'):
                    key = path[len(API_BASE_PATH):] + '/operations/' + item
                    self.assertIn(key, keys)
                    doc = requests.get(url + '/' + item.replace('/', '%2F') + '/docs', timeout=5)
                    self.assertEqual(doc.status_code, 200, doc.text)
                    self.assertIn(key, doc.json()['paths'])

        # A live declaration can also withdraw a previous path requirement.
        node.destroy_service(unsupported)
        node.destroy_service(sibling)
        for port in (DEFAULT_PORT, get_test_port(1)):
            self._wait_for_component(port, advertised=True, operations={'working', 'sum_parts'})
            origin = f'http://localhost:{port}'
            component = requests.get(origin + app_path, timeout=5).json()['is-located-on']
            for path in (app_path, component):
                operations = origin + path + '/operations'
                key = path[len(API_BASE_PATH):] + '/operations/sum_parts'
                self.assertIn(key, requests.get(operations + '/docs', timeout=5).json()['paths'])
                doc = requests.get(operations + '/sum_parts/docs', timeout=5)
                self.assertEqual(doc.status_code, 200, doc.text)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, shadow):
        """Both gateways must finish cleanly."""
        shadow.cleanup()
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES)
