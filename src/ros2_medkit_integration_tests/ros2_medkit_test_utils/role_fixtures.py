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

"""Manifests, demo-node processes and literal-table checks for role-list entity tests."""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix

from ros2_medkit_test_utils.constants import get_time_scale
from ros2_medkit_test_utils.role_access import is_rbac_denied, reached
from ros2_medkit_test_utils.ros_graph import wait_until

# Area chain plant > line > cell, a component chain rack > shelf, a component with an
# area and a parent component, and parent cycles of each kind. Apps are bound to demo
# nodes, so their data and operations exist.
TREE_MANIFEST = """\
manifest_version: "1.0"
metadata:
  name: "role-tree"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
  inherit_runtime_resources: true
areas:
  - id: plant
    name: "Plant"
    subareas:
      - id: line
        name: "Line"
        subareas:
          - id: cell
            name: "Cell"
  - id: yard
    name: "Yard"
  - id: acyc1
    name: "Area cycle one"
    parent_area: acyc2
  - id: acyc2
    name: "Area cycle two"
    parent_area: acyc1
  - id: aself
    name: "Area that is its own parent"
    parent_area: aself
components:
  - id: rack
    name: "Rack"
    area: cell
  - id: shelf
    name: "Shelf"
    parent_component_id: rack
  - id: both
    name: "Component with an area and a parent"
    area: yard
    parent_component_id: rack
  - id: ccyc1
    name: "Component cycle one"
    parent_component_id: ccyc2
  - id: ccyc2
    name: "Component cycle two"
    parent_component_id: ccyc1
  - id: loose
    name: "Component without area"
  - id: dup
    name: "Component whose id a runtime app shares"
apps:
  - id: a-temp
    name: "Temperature"
    is_located_on: shelf
    ros_binding: {node_name: temp_sensor, namespace: /powertrain/engine}
  - id: a-mon
    name: "Temperature monitor"
    is_located_on: shelf
    ros_binding: {node_name: temp_monitor, namespace: /powertrain/engine}
  - id: a-rpm
    name: "RPM"
    is_located_on: dup
    ros_binding: {node_name: rpm_sensor, namespace: /powertrain/engine}
  - id: a-calib
    name: "Calibration"
    is_located_on: both
    ros_binding: {node_name: calibration, namespace: /powertrain/engine}
  - id: a-probe
    name: "Probe"
    is_located_on: loose
    ros_binding: {node_name: role_probe, namespace: /probe}
  - id: a-cyc
    name: "App on a component cycle"
    is_located_on: ccyc1
functions:
  - id: f-temp
    name: "Temperature function"
    hosted_by: [a-temp]
"""

TREE_NODES = ['temp_sensor', 'temp_monitor', 'rpm_sensor', 'calibration', 'role_probe']
TREE_APPS = {'a-temp', 'a-mon', 'a-rpm', 'a-calib', 'a-probe', 'a-cyc'}
TREE_AREAS = {'plant', 'yard'}
TREE_TOPICS = {
    'a-temp': {'/powertrain/engine/temperature'},
    'a-mon': {'/powertrain/engine/temperature'},
    'a-rpm': {'/powertrain/engine/rpm'},
    'a-probe': {'/probe/battery', '/probe/battery/cell/voltage'},
}


def write_manifest(text, prefix='role-manifest-'):
    """Write ``text`` to a temporary manifest file and return its path."""
    directory = tempfile.mkdtemp(prefix=prefix)
    path = os.path.join(directory, 'manifest.yaml')
    with open(path, 'w') as handle:
        handle.write(text)
    return path


def start_demo_node(executable, name, namespace, env=None):
    """Start a demo executable of the integration package; stop it with ``stop_process``."""
    path = os.path.join(
        get_package_prefix('ros2_medkit_integration_tests'), 'lib',
        'ros2_medkit_integration_tests', executable)
    child_env = dict(os.environ)
    child_env.update(env or {})
    return subprocess.Popen(
        [path, '--ros-args', '-r', f'__node:={name}', '-r', f'__ns:={namespace}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=child_env)


def stop_process(process, timeout=15):
    """Interrupt ``process`` and wait for it; kill it if it does not end."""
    if process.poll() is None:
        process.send_signal(2)
        try:
            process.wait(timeout=timeout * get_time_scale())
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def wait_for_data(client, expected, timeout=60.0):
    """Wait, as admin, until each app lists its topics: ``{app_id: {topic, ...}}``.

    A hybrid gateway links graph topics to a declared app one refresh after the
    app appears.
    """
    missing = expected

    def linked():
        nonlocal missing
        missing = {}
        for app_id, topics in expected.items():
            response = client.request('admin', 'GET', f'/apps/{app_id}/data')
            listed = {i['id'] for i in response.json().get('items', [])} \
                if response.status_code == 200 else set()
            if not topics <= listed:
                missing[app_id] = topics - listed
        return not missing

    if not wait_until(linked, timeout=timeout, interval=0.5):
        raise AssertionError(f'topics not linked after {timeout}s: {missing}')


def admin_reaches(client, method, path, any_status=False):
    """Return the admin response when it reached a handler, else raise AssertionError.

    Admin is never refused by RBAC, so a refusal that follows on the same address
    is the lists and not a route or an entity that is missing. A GET must answer 200
    unless ``any_status`` is set, for families that answer 501.
    """
    response = client.request('admin', method, path)
    assert not is_rbac_denied(response), f'admin refused by RBAC on {method} {path}'
    assert reached(response), (
        f'admin did not reach a handler on {method} {path}: {response.status_code}')
    if method == 'GET' and not any_status:
        assert response.status_code == 200, f'admin GET {path} answered {response.status_code}'
    return response


def check_rows(case, client, rows, any_admin_status=False):
    """Check literal ``(role, method, path, allowed)`` rows against one gateway.

    Each address gets the admin precondition once. Returns the number of allowed and
    refused rows, so the caller can require both to be non-zero.
    """
    checked = set()
    counts = {True: 0, False: 0}
    for role, method, path, allowed in rows:
        if (method, path) not in checked:
            admin_reaches(client, method, path, any_admin_status)
            checked.add((method, path))
        with case.subTest(role=role, method=method, path=path):
            response = client.request(role, method, path)
            denied = is_rbac_denied(response)
            case.assertEqual(
                not denied, allowed, f'{role} {method} {path}: {response.status_code}')
        counts[allowed] += 1
    return counts[True], counts[False]
