# ros2_medkit_msgs

ROS 2 message and service definitions for the ros2_medkit fault management system.

## Overview

This package provides the interface definitions used by the fault management components:

- **FaultManager** (`ros2_medkit_fault_manager`) - Central fault aggregation and lifecycle management
- **FaultReporter** (`ros2_medkit_fault_reporter`) - Client library for fault reporting
- **Gateway** (`ros2_medkit_gateway`) - REST API endpoints for fault access

## Messages

### Fault.msg

Core fault data model representing one fault record with AUTOSAR DEM-style debounce filtering.

A record is identified by the pair (`fault_code`, owner). A code listed with `per_source: true`
in `fault_thresholds.yaml` has one record per reporting source, owned by the `source_id` of the
`ReportFault` call. Every other code has one record shared by all its sources, owned by the
reserved id `*`, which `ReportFault` refuses as a `source_id`. Each record has its own status,
debounce counter, `occurrence_count`, severity and timestamps, and is cleared on its own. The
services that act on a single record (`ClearFault`, `GetFault`, `GetSnapshots`, `GetRosbag`) carry
a `source_id` request field. It names the owner (`*` for a shared record). A reporting source that
owns no record reaches the record it reports into, and so does a source whose own record is CLEARED
while the code now sends its reports to another record. An empty `source_id` is unscoped: it means
the one record of the `fault_code` that is not CLEARED. With several active records, a code
configured shared means its shared record only while that record is active; otherwise the call
fails as ambiguous, and an old per-source record left from before a switch to shared is reached with
its `source_id`. With none active, a shared code means its shared record and a code with one record
means that one.

| Field | Type | Description |
|-------|------|-------------|
| `fault_code` | string | Global fault identifier (e.g., "MOTOR_OVERHEAT") |
| `severity` | uint8 | Severity level (use SEVERITY_* constants) |
| `description` | string | Human-readable description |
| `first_occurred` | builtin_interfaces/Time | When the current occurrence started; reset when a FAILED event reactivates a CLEARED fault, so it moves with `occurrence_count` |
| `last_occurred` | builtin_interfaces/Time | When fault last occurred (FAILED events only) |
| `last_passed` | builtin_interfaces/Time | When fault last reported PASSED (zero = never) |
| `occurrence_count` | uint32 | Times this fault has occurred, counted on edges (first FAILED, then each FAILED that arrives while CLEARED). Repeats within one occurrence do not increment it |
| `status` | string | Current status (see STATUS_* constants) |
| `reporting_sources` | string[] | Every source that reported this record: one for a per-source record, all of them for a shared one |
| `owner` | string | Owner of the record: the reporting source of a per-source record, `*` for a shared one |

**Severity Levels:**
| Constant | Value | Description |
|----------|-------|-------------|
| `SEVERITY_INFO` | 0 | Informational, no action required |
| `SEVERITY_WARN` | 1 | May require attention, no impact on functionality |
| `SEVERITY_ERROR` | 2 | Impacts functionality, requires intervention |
| `SEVERITY_CRITICAL` | 3 | Severe, may compromise safety or system operation. Bypasses debounce. |

**Status Constants:**
| Constant | Description |
|----------|-------------|
| `STATUS_PREFAILED` | Debounce counter < 0 but above confirmation threshold |
| `STATUS_PREPASSED` | Debounce counter > 0 but below healing threshold |
| `STATUS_CONFIRMED` | Fault confirmed (counter <= threshold, e.g., -3) |
| `STATUS_HEALED` | Fault healed by PASSED events (if healing enabled) |
| `STATUS_CLEARED` | Fault manually cleared via ClearFault service |

**Status Lifecycle (Debounce Model):**
```
PREFAILED ←→ PREPASSED → HEALED (retained)
    ↓
CONFIRMED → CLEARED (manual)
```
- FAILED events decrement counter (towards confirmation)
- PASSED events increment counter (towards healing)
- CRITICAL severity bypasses debounce and confirms immediately

### FaultEvent.msg

Real-time fault event notification published on `/fault_manager/events` (`RELIABLE` + `VOLATILE`, for live consumers such as triggers and freeze-frames) and `/fault_manager/events_history` (`RELIABLE` + `TRANSIENT_LOCAL`, depth 100, for gateway SSE restart recovery). `ros2_medkit_gateway` and `ros2_medkit_fault_manager` must come from the same release so the gateway's SSE subscription matches `/fault_manager/events_history`.

| Field | Type | Description |
|-------|------|-------------|
| `event_type` | string | Event type (see constants below) |
| `fault` | Fault | The fault data (state after event) |
| `timestamp` | builtin_interfaces/Time | When the event occurred |
| `auto_cleared_codes` | string[] | Symptom codes auto-cleared with the root cause (correlation) |

**Event Types:**
| Constant | Trigger |
|----------|---------|
| `EVENT_CONFIRMED` | Fault transitions PREFAILED → CONFIRMED |
| `EVENT_CLEARED` | Fault ends: CLEARED via ClearFault, or HEALED by PASSED events (`fault.status` tells which) |
| `EVENT_UPDATED` | Fault data changes without status transition |

## Services

### ReportFault.srv

Report a fault event (FAILED or PASSED) to the FaultManager.

**Request:**
| Field | Type | Description |
|-------|------|-------------|
| `fault_code` | string | Global identifier (UPPER_SNAKE_CASE, max 256 chars; alphanumerics, `_`, `-` and `.` only) |
| `event_type` | uint8 | Event type: EVENT_FAILED (0) or EVENT_PASSED (1) |
| `severity` | uint8 | Severity level (0-3, only for FAILED events) |
| `description` | string | Human-readable description (only for FAILED events) |
| `source_id` | string | Reporting node FQN (e.g., "/powertrain/engine/temp_sensor") |

**Response:**
| Field | Type | Description |
|-------|------|-------------|
| `accepted` | bool | True if the event was accepted |

**Event Types:**
- `EVENT_FAILED` (0): Fault condition detected - decrements debounce counter
- `EVENT_PASSED` (1): Fault condition cleared - increments debounce counter

### ListFaults.srv

Query faults with optional filtering.

**Request:**
| Field | Type | Description |
|-------|------|-------------|
| `filter_by_severity` | bool | If true, filter by severity field; if false, return all severities |
| `severity` | uint8 | Severity level (0-3), only used if filter_by_severity is true |
| `statuses` | string[] | Statuses to include (empty = CONFIRMED only) |

**Response:**
| Field | Type | Description |
|-------|------|-------------|
| `faults` | Fault[] | Matching faults |

**Examples:**
- Default (active faults): `filter_by_severity=false, statuses=[]` → all CONFIRMED faults
- Only errors: `filter_by_severity=true, severity=2, statuses=[]` → CONFIRMED with ERROR
- All faults: `filter_by_severity=false, statuses=["PREFAILED", "CONFIRMED", "CLEARED"]`
- Historical: `filter_by_severity=false, statuses=["CLEARED"]`

### ClearFault.srv

Clear/acknowledge one fault record. Cleared records are retained and queryable with
`statuses=["CLEARED"]`.

**Request:**
| Field | Type | Description |
|-------|------|-------------|
| `fault_code` | string | The fault code to clear |
| `source_id` | string | Owner of the record (`*` for a shared record), or a source that reports into it. Empty means unscoped and follows the rule above: the one active record; with several, the shared record of a shared code while it is active; with none, the shared record or the only record. Otherwise it fails with a message beginning `ambiguous:` and clears nothing |
| `skip_correlation_auto_clear` | bool | When `true`, only the requested fault_code is cleared; symptom faults that the correlation engine would normally auto-clear via `auto_clear_with_root` rules are left untouched. Default `false` (cascade clear). The gateway sets this to `true` on per-entity `DELETE /{entity-path}/faults/{fault_code}` so that an operator with access to one entity cannot cascade-clear correlated symptoms reported by apps in other entities. |

**Response:**
| Field | Type | Description |
|-------|------|-------------|
| `success` | bool | True if fault was cleared |
| `message` | string | Status or error message |
| `auto_cleared_codes` | string[] | Symptom fault codes auto-cleared with the root cause (empty when `skip_correlation_auto_clear=true`) |

> **Note:** `skip_correlation_auto_clear` was added in `ros2_medkit_msgs` post-0.4.0, and `source_id`
> after it. `source_id` was also added to `GetFault`, `GetSnapshots` and `GetRosbag` (request),
> `fault_owners` to `GetRosbag` (response), `owner` to `Fault`, `source_id` to `MutedFaultInfo`, and
> `fault_owners` and `representative_owner` to `ClusterInfo`. Adding a field changes the type hash.
> Ten interfaces change: `Fault`, `FaultEvent`, `ListFaults` and `ListFaultsForEntity` (they contain
> `Fault`), `MutedFaultInfo` and `ClusterInfo`, and `ClearFault`, `GetFault`, `GetSnapshots` and
> `GetRosbag`. `ReportFault` keeps its hash, so reporters that were not rebuilt keep working. Every
> other client of the fault manager must be rebuilt against this `ros2_medkit_msgs`, including
> out-of-tree callers that use `ros2 service call` or a generated client. A peer that was not rebuilt
> gets no error: on Jazzy with Fast DDS it gets no fault events and its `ListFaults`, `GetFault` and
> `ClearFault` calls never answer, and with Cyclone DDS `ListFaults` returns wrong entries.

## Usage

### C++

```cpp
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"

// Create a fault message
ros2_medkit_msgs::msg::Fault fault;
fault.fault_code = "MOTOR_OVERHEAT";
fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
fault.status = ros2_medkit_msgs::msg::Fault::STATUS_CONFIRMED;
```

### Python

```python
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

# Create a fault message
fault = Fault()
fault.fault_code = "MOTOR_OVERHEAT"
fault.severity = Fault.SEVERITY_ERROR
fault.status = Fault.STATUS_CONFIRMED
```

## Building

```bash
colcon build --packages-select ros2_medkit_msgs
source install/setup.bash  # or setup.zsh for zsh users
```

## Verifying

```bash
ros2 interface show ros2_medkit_msgs/msg/Fault
ros2 interface show ros2_medkit_msgs/srv/ReportFault
```

## License

Apache-2.0
