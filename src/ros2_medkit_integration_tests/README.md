# ros2_medkit_integration_tests

Integration tests, demo nodes, and shared test utilities for ros2_medkit.

## Overview

This package contains everything needed to validate the ros2_medkit system
end-to-end:

- **Demo nodes** -- automotive-themed C++ nodes (sensors, actuators, services,
  actions) that produce realistic ROS 2 traffic for testing
- **Feature tests** -- focused tests that validate individual API features
  (data access, operations, faults, SSE, CORS, auth, etc.)
- **Scenario tests** -- end-to-end stories that exercise multi-step workflows
  (fault lifecycle, action execution, discovery modes, subscriptions, etc.)
- **Shared test library** (`ros2_medkit_test_utils`) -- base test case,
  launch helpers, and assertion utilities shared across all test files

## Package Structure

```
ros2_medkit_integration_tests/
  demo_nodes/           # C++ demo node sources
  launch/               # demo_nodes.launch.py
  ros2_medkit_test_utils/
    __init__.py
    constants.py        # DEFAULT_PORT, timeouts
    coverage.py         # GCOV_PREFIX helpers for CI
    gateway_test_case.py  # GatewayTestCase base class
    launch_helpers.py   # create_test_launch(), DEMO_NODE_REGISTRY
    service_round_trip.py  # answer_once_each(): one answer per client before a test acts
    freeze_frames.py    # entity freeze frames over HTTP, and the fault manager calls
  test/
    features/           # Focused API feature tests
    scenarios/          # End-to-end workflow tests
```

## Running Tests

```bash
# Build everything
colcon build --symlink-install
source install/setup.bash

# All integration tests
colcon test --packages-select ros2_medkit_integration_tests
colcon test-result --verbose

# Single test
colcon test --packages-select ros2_medkit_integration_tests \
  --ctest-args -R test_data_read

# Feature tests only
colcon test --packages-select ros2_medkit_integration_tests \
  --ctest-args -L feature

# Scenario tests only
colcon test --packages-select ros2_medkit_integration_tests \
  --ctest-args -L scenario
```

## Demo Nodes

Launch all demo nodes for manual testing or the web UI:

```bash
ros2 launch ros2_medkit_integration_tests demo_nodes.launch.py
```

| Node | Namespace | Type | Description |
|------|-----------|------|-------------|
| `temp_sensor` | `/powertrain/engine` | Publisher | Engine temperature (2 Hz) |
| `rpm_sensor` | `/powertrain/engine` | Publisher | RPM readings (2 Hz) |
| `pressure_sensor` | `/chassis/brakes` | Publisher | Brake pressure (2 Hz) |
| `status_sensor` | `/body/door/front_left` | Publisher | Door open/closed (0.5 Hz) |
| `lidar_sensor` | `/perception/lidar` | Publisher + Fault reporter | LaserScan with fault detection |
| `actuator` | `/chassis/brakes` | Subscriber + Publisher | Brake actuator (command/feedback) |
| `controller` | `/body/lights` | Subscriber + Publisher | Light controller (command/status) |
| `calibration` | `/powertrain/engine` | Service | Trigger-based calibration |
| `long_calibration` | `/powertrain/engine` | Action | Fibonacci-based long-running action |
| `dual_calibration` | `/testrig/dual` | Services + Actions | `left/calibrate` and `right/calibrate`, `left/sweep` and `right/sweep` - one provider carrying each operation short name twice, so the ROS path is the only id that separates the copies |

### Role list tests

Tests named `test_role_lists_*` and `test_hide_inaccessible_*` carry the CTest
label `role_lists`, which selects them in a local run. CI runs them in `role-lists` in
`ci.yml` (one per distro) and in the sanitizer shards, and leaves them out of the other
workspace sweeps. `test_hide_inaccessible_scale` and `test_hide_inaccessible_deep_tree` also carry
`timing_budget`: they compare response times, so they run only in the optimized
`role-lists` job and not under coverage or a sanitizer. Helpers:
`ros2_medkit_test_utils/role_access.py` (a token per role, the RBAC-denial
predicate, route sweeps), `role_fixtures.py` (a manifest with an area chain, a
component chain and parent cycles, demo nodes started and stopped by the test,
literal-row checks with the admin precondition) and `startup_probe.py` (runs
`gateway_node` as a child that must start or must refuse to).
`demo_role_probe_node` (`role_probe`) publishes topics with awkward names, among
them one named like a peer prefix, and declares `param_count` parameters and the
parameters `gain.p`, `gainXp` and `gain+(p)`, and one string parameter per name in
`extra_params`. A non-empty `text` parameter is published on the topic `text`. It has no
built-in parameter services:
it serves the six itself, counts `list_parameters` and `get_parameters` calls (service
`probe_param_calls` answers `<list calls> <get calls>`), and declares `probe_late` on a
call of `probe_declare`. `liblist_test_plugin.so` owns two apps whose data lists carry an
`id` (`plugin_ids`) and none (`plugin_noid`); a list `x-medkit` with an extra `note` field
and, when the environment variable `LIST_TEST_PLUGIN_ERROR_ENTITY` is set, a third app
(`plugin_err`) whose data list answers with an error that names a hidden item. The variable
is set on one gateway only, because an erroring entity breaks the peer entity sync.
`LIST_TEST_PLUGIN_MAP_ENTITY` adds `plugin_map`, whose data list holds `items` as an object,
and `LIST_TEST_PLUGIN_ORPHAN_ENTITY` adds `plugin_orphan`, whose parent component
`list_plugin_ghost` exists nowhere. With `LIST_TEST_PLUGIN_LIFECYCLE` set, the plugin's
entities report a ready status with all five lifecycle transitions and refuse to run one.
`test_role_lists_churn`, `test_role_lists_aggregation` and
`test_hide_inaccessible_whole_view` run a second gateway on a second ROS domain.
`test_role_lists_forwarded_errors` uses a small HTTP server in the test process as the
peer, to answer with errors no gateway sends.
`test_hide_inaccessible_example` reads the manifest and the configuration of the
three-level example from `docs/tutorials/authentication.rst` and starts them as written.

```bash
ctest --test-dir build/ros2_medkit_integration_tests -L role_lists --output-on-failure
```

### Crash reports

Every demo binary installs a fatal-signal handler before anything else runs.
Most get it from `run_demo_node()` in
`include/ros2_medkit_integration_tests/demo_node_main.hpp`; the two that cannot
use that helper - `unresponsive_param_node` and `managed_lifecycle_node`, which
own their shutdown sequence - call `install_crash_backtrace()` themselves. A node killed by `SIGSEGV`,
`SIGBUS` or `SIGABRT` writes its stack to stderr, so launch_testing captures it
with the rest of the process output:

```
MEDKIT-CRASH signal=SIGSEGV
/path/to/demo_brake_pressure_sensor(+0x129cb) [0x5603199349cb]
/opt/ros/<distro>/lib/libfastdds.so.3(...) [0x...]
MEDKIT-CRASH end
```

Grep a CI log for `MEDKIT-CRASH` to find one. Frames from our own binaries come
back as `binary(+0xOFFSET)` because the release build has no exported symbols;
resolve them with `addr2line -e <binary> <offset>`. The process still dies from
the original signal, so the exit status a test asserts on is unchanged.

This exists because a node that dies during startup otherwise leaves nothing at
all: no output, and no core file, since a container cannot set the host's
`core_pattern`.

## Writing New Tests

### Feature Test Template

Feature tests validate a single API capability:

```python
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

def generate_test_description():
    return create_test_launch(
        demo_nodes=['temp_sensor'],
        fault_manager=False,
    )

class TestMyFeature(GatewayTestCase):
    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {'temp_sensor'}

    def test_something(self):
        data = self.get_json('/apps')
        self.assertGreater(len(data['items']), 0)
```

### Scenario Test Template

Scenario tests exercise multi-step workflows with numbered test methods:

```python
class TestMyScenario(GatewayTestCase):
    MIN_EXPECTED_APPS = 2
    REQUIRED_APPS = {'lidar_sensor'}

    def test_01_first_step(self):
        """Step 1 description. @verifies REQ_XXX"""
        ...

    def test_02_second_step(self):
        """Step 2 depends on step 1."""
        ...
```

### Key GatewayTestCase Methods

- `get_json(path)` -- GET request, assert 200, return parsed JSON
- `delete_request(path, expected_status)` -- DELETE with status check
- `assert_entity_exists(entity_type, entity_id)` -- GET entity, assert exists
- `assert_entity_list_contains(entity_type, ids)` -- assert IDs in list
- `wait_for_fault(endpoint, fault_code)` -- poll until fault appears
- `wait_for_operation(endpoint, op_id)` -- poll until operation discovered
- `create_execution(endpoint, op_id, input_data)` -- POST to create execution
- `wait_for_execution_status(endpoint, statuses)` -- poll execution status

## Requirements Traceability

Tests are tagged with `# @verifies REQ_XXX` in docstrings. Run the
verification script to update the traceability matrix:

```bash
python scripts/generate_verification.py
```

## License

Apache-2.0
