# ros2_medkit_fault_reporter

Client library for easy fault reporting to the central FaultManager.

## Overview

The FaultReporter library provides a simple API for ROS 2 nodes to report faults.
Just call `report()` when something goes wrong - the fault is immediately confirmed.

## Quick Start

```cpp
#include "ros2_medkit_fault_reporter/fault_reporter.hpp"

class MyNode : public rclcpp::Node {
 public:
  MyNode() : Node("my_node") {
    reporter_ = std::make_unique<ros2_medkit_fault_reporter::FaultReporter>(
        shared_from_this(), get_fully_qualified_name());
  }

  void check_sensor() {
    if (sensor_error_detected()) {
      reporter_->report("SENSOR_FAILURE",
                        ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                        "Sensor communication timeout");
    }
  }

 private:
  std::unique_ptr<ros2_medkit_fault_reporter::FaultReporter> reporter_;
};
```

That's it! The fault will be immediately confirmed in FaultManager.

### Using with a lifecycle node

`FaultReporter` also works inside an `rclcpp_lifecycle::LifecycleNode` — construct it from the node
directly (no `shared_from_this()` needed), typically in `on_configure()`:

```cpp
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros2_medkit_fault_reporter/fault_reporter.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class MyLifecycleNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  MyLifecycleNode() : LifecycleNode("my_node") {}

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    reporter_ = std::make_unique<ros2_medkit_fault_reporter::FaultReporter>(
        *this, get_fully_qualified_name());
    return CallbackReturn::SUCCESS;
  }

 private:
  std::unique_ptr<ros2_medkit_fault_reporter::FaultReporter> reporter_;
};
```

### Constructors

`FaultReporter` can be built from whichever handle you have:

- `FaultReporter(rclcpp::Node & node, source_id[, service_name])`
- `FaultReporter(rclcpp::Node::SharedPtr node, source_id[, service_name])`
- `FaultReporter(rclcpp_lifecycle::LifecycleNode & node, source_id[, service_name])`
- `FaultReporter(rclcpp_lifecycle::LifecycleNode::SharedPtr node, source_id[, service_name])`
- `FaultReporter(node_base, node_graph, node_services, node_params, logger, source_id[, service_name])`
  — the interface-based constructor the others delegate to, for custom wiring.

## Features

- **Simple API**: Just call `report()` to report a fault
- **Lifecycle node support**: Construct from a regular `Node` or an `rclcpp_lifecycle::LifecycleNode`
- **Local Filtering** (optional): Suppress repeated faults until threshold is met
- **Confirmed delivery**: each report is kept until the FaultManager answers, also while no FaultManager runs
- **Per-fault tracking**: Each fault_code has independent filtering
- **Severity bypass**: High-severity faults bypass local filtering
- **ROS-free core**: `ReporterCore` (filtering and report building) builds without ROS, see below

## API

### `report(fault_code, severity, description)`

Report a fault occurrence. With default FaultManager settings, the fault is immediately confirmed.

```cpp
reporter_->report("MOTOR_OVERHEAT",
                  ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                  "Motor temperature exceeded safe limit");
```

### `report_passed(fault_code)` (Advanced)

Report that a fault condition has cleared. PASSED events are filtered by the same threshold and window as FAILED events. Use this when FaultManager is configured with debounce filtering and healing enabled.

```cpp
reporter_->report_passed("MOTOR_OVERHEAT");
```

### `report_passed_unfiltered(fault_code)` (Advanced)

Send one PASSED event now, past the local filter, and clear the filter's FAILED and PASSED
counts for that code, so its next occurrence is counted from zero. For a caller that decides
itself when a condition has cleared and wants exactly one PASSED for it, such as the log
bridge healing a log line that stopped. Like every report, it waits while the FaultManager is
absent, and it is dropped when `max_pending` reports of this reporter already wait and none of them
is a repeat. It returns `true` only when the PASSED was queued, so a caller that sees `false` keeps
its condition and tries again later.

```cpp
if (!reporter_->report_passed_unfiltered("LOG_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_a1b2c3d4")) {
  // Dropped: try again on the next check.
}
```

## Local Filtering

The reporter includes optional local filtering to reduce noise from repeated fault occurrences.
Only forwards the fault to FaultManager after threshold is reached within a time window.

### Configuration

```yaml
my_node:
  ros__parameters:
    fault_reporter:
      local_filtering:
        enabled: true           # Enable local filtering (default: true)
        default_threshold: 3    # Reports needed before forwarding
        default_window_sec: 10.0  # Time window in seconds
        bypass_severity: 2      # ERROR and CRITICAL bypass filtering
```

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `fault_reporter.local_filtering.enabled` | bool | true | Enable/disable local filtering |
| `fault_reporter.local_filtering.default_threshold` | int | 3 | Reports needed before forwarding |
| `fault_reporter.local_filtering.default_window_sec` | double | 10.0 | Time window in seconds |
| `fault_reporter.local_filtering.bypass_severity` | int | 2 | Severity level that bypasses filtering |

A `default_threshold` above `INT_MAX` or a `bypass_severity` outside `[0, 255]` is replaced by its
default and logged as a warning. A `default_threshold` below 1 becomes 1. A `default_window_sec` that
is NaN, infinite or not positive becomes 1.0. These last two are not logged.

## Delivery

`report()`, `report_passed()` and `report_passed_unfiltered()` return at once. The reporter keeps each report until the
FaultManager answers it, also while no FaultManager runs.

- **FaultManager absent:** while the service is not visible the reporter sends nothing and the reports wait. When the
  service appears, the first report of each fault code goes out after a random time between `ack_timeout_sec` and twice
  that. So many reporters do not send at the same moment, and the FaultManager has time to discover them. A request that
  was in flight when the service vanished is sent again the same way.
  One warning is logged when reports start to wait and one info line when the service is back.
- **No answer:** the reporter sends the report again. The first wait is `ack_timeout_sec`. Each later wait is random
  between `ack_timeout_sec` and an upper limit that doubles every time, up to `max_backoff_sec`. A client can see the
  service before the server has matched it, and a request sent then is lost: the resend covers that gap.
  The first answer to any of the last 4 attempts counts, so a FaultManager that answers later than `ack_timeout_sec`
  does not hold up the reports behind.
- **After a crash** the dead FaultManager can look visible for some seconds, until its DDS lease ends. A new one that
  starts in that time gets the waiting reports at their next resend, within `max_backoff_sec`.
- **Fast DDS shared memory:** a FaultManager that is killed, or stopped for some seconds and resumed (SIGSTOP, a
  debugger, a starved machine), can leave a process with a shared memory port that nobody writes to any more. The
  reporter and the running FaultManager then still see each other, but requests or answers do not arrive, and this can
  last until that process restarts. UDP only avoids it: `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` for all processes. That
  variable has no effect with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` or `ROS_LOCALHOST_ONLY=1`: rmw_fastrtps then adds
  shared memory itself. For this host only, load a Fast DDS XML profile with a UDP transport on `127.0.0.1` (example:
  `test/loopback_udp.xml`), set `ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT` and leave `ROS_LOCALHOST_ONLY` unset.
- **Refused:** an answer `accepted=false` drops the report with a warning that names the fault code. The reason is in
  the FaultManager log.
- **Order:** per fault code only one request is in flight, and later ones wait behind it. The manager
  receives the events of one code in the order they were reported.
- **Queue full:** at most `max_pending` reports wait, all codes of one reporter together. Past that the code with the
  most waiting reports gives up its oldest repeat, a report followed by one with the same event and severity, so a new
  code still gets in. The order of FAILED and PASSED does not change. One warning is logged per code when its repeats
  start to be dropped. When no code has a repeat, the new report is dropped with a warning. This is a safety net: set
  `max_pending` so that it is not reached.
- **Client queue:** the client holds `reply_queue_depth` requests and responses, 100 by default (the
  default service QoS holds 10). The responses include answers to every other client of the
  service, which the client drops when it reads them. If more requests wait for the manager, or
  more answers arrive while the node is not spun, the oldest are dropped. Their reports are sent
  again. After a write stall the FaultManager answers up to its
  `report_fault_queue_depth` (100 by default) reports at once, so keep `reply_queue_depth` at least
  that large.
- **Duplicates:** if the manager answers later than `ack_timeout_sec`, the report is sent again. The copy merges into the
  reporter's newest request of that fault code and counts once, while the manager has not sent that
  answer and no `ClearFault` of the code arrived after it. A copy sent after a lost response, or
  after a `ClearFault` of its code, counts once more toward the manager's debounce. A FaultManager that just started
  loses its answer to a reporter it has not discovered yet. The delay of the reports that waited for it makes this
  rare, and a longer `ack_timeout_sec` makes it rarer when many reporters wait. A new fault code is sent at once.
- **Spinning:** responses and retries need the node to be spun. Every constructor puts the retry
  timer on the node; the raw interfaces constructor without a timers interface uses the node's
  default callback group.
- **Destroyed reporter:** destroying a reporter does not cancel its reports. The ones still waiting
  are sent like any other, as long as the node is spun. They are kept only while all reports held for the destroyed
  reporters of the ROS context fit its own `max_pending`; the rest of its reports is dropped with a warning per fault
  code. Reports already held for other reporters stay, also when they are more than its `max_pending`: the nodes of one
  context can have different settings.
- **Shutdown:** when the ROS context shuts down, the reports still waiting are dropped with one warning per fault code.

A report can still be lost when:

- the process of the reporter ends, by a crash or a shutdown, before the FaultManager answered;
- `max_pending` reports wait and none is a repeat: that many different fault codes, or a code that changes between
  FAILED and PASSED that often;
- `max_attempts` is set and a visible FaultManager does not answer in time;
- the FaultManager answers `accepted=false`.

Two recommendations:

- Restart the FaultManager automatically, for example with `respawn=True` on its launch `Node` or with systemd. The
  launch files of this repository do not restart it.
- Report a fault when it starts, not on every loop. Reports of ERROR and CRITICAL pass the local filter every time, so a
  loop fills the queue with repeats while the FaultManager is away.

| Parameter | Type | Default | Range | Why |
|-----------|------|---------|-------|-----|
| `fault_reporter.delivery.ack_timeout_sec` | double | 0.5 | 0.05 - 60 | Well above a local round trip, short enough to recover within a second |
| `fault_reporter.delivery.max_backoff_sec` | double | 5.0 | 0.05 - 300 | Longest wait before a resend; below `ack_timeout_sec` it has no effect |
| `fault_reporter.delivery.max_attempts` | int | 0 | 0 - 100 | 0 is no limit. Attempts count only while the FaultManager is visible |
| `fault_reporter.delivery.max_pending` | int | 1024 | 1 - 100000 | Bounds memory when the manager does not answer |
| `fault_reporter.delivery.reply_queue_depth` | int | 100 | 1 - 65536 | Holds the FaultManager's answers to a burst of its default `report_fault_queue_depth` |

A value outside its range (a NaN timeout, an integer beyond the range) is replaced by its default and
logged as a warning.

## ROS-free core

The package has two parts. The core compiles without ROS and without DDS setup.
`scripts/check_cores_without_ros` builds it with plain CMake, runs a check program against it with no
ROS, and fails when the program links rclcpp. The unit test `test_validate_filter_params` links only
the core. The other unit tests link `fault_reporter_lib`, which uses rclcpp.

- **Core** (`fault_reporter_core`, static library): `core::ReporterCore`, `LocalFilter` and `core::DeliveryQueue`. The core
  applies the local filter, builds a `ros2_medkit::fault_detection::FaultReport` and hands each report
  that passed the filter to a sink function (`core::ReportSink`). `core::validate_filter_params()` turns
  raw int64 and double parameter values into a valid `FilterConfig` and reports the replaced values as
  warnings. `LocalFilter` is guarded by a mutex. `core::DeliveryQueue` holds the waiting reports and decides what to
  send when; it is given the time and whether the FaultManager is visible. The core links only the header-only
  `ros2_medkit_fault_detection`, so it needs no library besides the C++17 standard library.
- **ROS adapter** (`fault_reporter_lib`, shared library): `FaultReporter` reads the ROS parameters,
  owns the `ReportFault` service client, sends the requests the delivery queue asks for and hands it the answers.

The core and the neutral types (`ros2_medkit_fault_detection/fault_types.hpp`) carry no ROS type.

### Plain-CMake build

`cmake/fault_reporter_core.cmake` is plain CMake (3.16 or newer, C++17), no ament. The ament build
includes it by path, and so does `scripts/check_cores_without_ros`. The two package directories
`ros2_medkit_fault_detection` and `ros2_medkit_fault_reporter` must stay side by side, because the file
finds the detection header at `../ros2_medkit_fault_detection/include`.

```cpp
#include "ros2_medkit_fault_reporter/core/reporter_core.hpp"

namespace core = ros2_medkit_fault_reporter::core;
core::ReporterCore reporter("my_source", ros2_medkit_fault_reporter::FilterConfig{},
                            [](const ros2_medkit::fault_detection::FaultReport & report) { /* send it */ });
reporter.report("SENSOR_FAILURE", ros2_medkit::fault_detection::severity::kError, "timeout");
```

There is one definition of the target. It is not installed or exported.
`scripts/check_cores_without_ros/run.sh` builds and runs the core on Ubuntu 20.04 with gcc 9, the oldest
compiler the cores are checked with.

## Advanced: Debounce Integration

When FaultManager is configured with debounce filtering (`confirmation_threshold < -1`),
you can use `report_passed()` to signal that a fault condition has cleared:

```cpp
void check_sensor() {
  if (sensor_error_detected()) {
    // Fault condition detected
    reporter_->report("SENSOR_FAILURE",
                      ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                      "Sensor timeout");
  } else if (was_sensor_failing()) {
    // Fault condition cleared - helps with healing
    reporter_->report_passed("SENSOR_FAILURE");
  }
}
```

See [ros2_medkit_fault_manager README](https://github.com/selfpatch/ros2_medkit/blob/main/src/ros2_medkit_fault_manager/README.md) for debounce configuration details.

## Building

```bash
colcon build --packages-select ros2_medkit_fault_reporter
```

## Testing

```bash
colcon test --packages-select ros2_medkit_fault_reporter
colcon test-result --verbose
```

## License

Apache-2.0
