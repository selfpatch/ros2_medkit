ros2_medkit_fault_reporter
==========================

This section contains design documentation for the ros2_medkit_fault_reporter library.

Overview
--------

The FaultReporter library provides a simple, reusable API for ROS 2 nodes to report
faults to the central ``ros2_medkit_fault_manager``. It includes optional local
filtering to reduce noise from repeated fault occurrences.

Architecture
------------

The following diagram shows the relationships between the main components.

.. plantuml::
   :caption: ROS 2 Medkit Fault Reporter Class Architecture

   @startuml ros2_medkit_fault_reporter_architecture

   skinparam linetype ortho
   skinparam classAttributeIconSize 0

   title ROS 2 Medkit Fault Reporter - Class Architecture

   package "ROS 2 Framework" {
       class "rclcpp::Node" {
           +create_client()
           +get_logger()
           +declare_parameter()
           +get_parameter()
       }
   }

   package "ros2_medkit_msgs" {
       class "srv::ReportFault" {
           +Request: fault_code, severity, description, source_id
           +Response: success, message
       }
   }

   package "ros2_medkit_fault_reporter" {

       class FaultReporter {
           - node_: rclcpp::Node::SharedPtr
           - source_id_: string
           - client_: ServiceClient<ReportFault>
           - core_: ReporterCore
           - logger_: rclcpp::Logger
           --
           + FaultReporter(node, source_id, service_name)
           + report(fault_code, severity, description): void
           + is_service_ready(): bool
           + filter(): const LocalFilter&
           --
           - load_parameters(node_params, logger): FilterConfig {static}
           - send_report(report: FaultReport): void
       }

       class ReporterCore {
           - source_id_: string
           - filter_: LocalFilter
           - sink_: ReportSink
           --
           + report(fault_code, severity, description): bool
           + report_passed(fault_code): bool
           + filter(): const LocalFilter&
       }

       class DeliveryQueue {
           - config_: DeliveryConfig
           - queues_: map<string, CodeQueue>
           --
           + push(report): Pushed
           + set_visible(visible, now): vector<string>
           + take_due(now): Due
           + answered(code, id): bool
       }

       class LocalFilter {
           - config_: FilterConfig
           - trackers_: map<string, FaultTracker>
           - mutex_: std::mutex
           --
           + LocalFilter(config)
           + should_forward(fault_code, severity): bool
           + reset(fault_code): void
           + reset_all(): void
           + config(): const FilterConfig&
           + set_config(config): void
           --
           - cleanup_expired(tracker, now): void
       }

       class FilterConfig <<struct>> {
           + enabled: bool = true
           + default_threshold: int = 3
           + default_window_sec: double = 10.0
           + bypass_severity: uint8 = 2
       }

       class FaultTracker <<struct>> {
           + timestamps: vector<time_point>
       }
   }

   package "ros2_medkit_fault_manager" {
       class FaultManagerNode {
           ~/report_fault service
       }
   }

   ' Relationships
   FaultReporter --> "rclcpp::Node" : uses
   FaultReporter *-down-> ReporterCore : owns
   FaultReporter *-down-> DeliveryQueue : owns
   ReporterCore *-down-> LocalFilter : owns
   LocalFilter --> FilterConfig : configured by
   LocalFilter o--> FaultTracker : per fault_code
   FaultReporter ..> "srv::ReportFault" : calls
   FaultReporter ..> FaultManagerNode : calls service

   @enduml

Main Components
---------------

1. **FaultReporter** - The main public API for fault reporting

   - Takes a ``rclcpp::Node::SharedPtr`` and ``source_id`` in constructor
   - Creates a service client to ``/fault_manager/report_fault``
   - Loads filter configuration from ROS parameters
   - Provides simple ``report(fault_code, severity, description)`` method
   - Integrates ``LocalFilter`` to reduce noise from repeated faults, through ``ReporterCore``
   - Non-blocking service calls; each report is kept until the manager answers it

2. **LocalFilter** - Per-fault-code filtering with threshold and time window

   - Tracks fault occurrences per ``fault_code``
   - Only forwards to FaultManager when threshold is met within time window
   - High-severity faults (ERROR, CRITICAL) bypass filtering by default
   - Thread-safe: protected by mutex for concurrent access
   - Configurable via ``FilterConfig``

3. **FilterConfig** - Configuration for local filtering behavior

   - ``enabled``: Enable/disable filtering (default: true)
   - ``default_threshold``: Number of reports before forwarding (default: 3)
   - ``default_window_sec``: Time window in seconds (default: 10.0)
   - ``bypass_severity``: Severity level that bypasses filtering (default: ERROR=2)

4. **ReporterCore** - ROS-free filtering and report building (``core/reporter_core.hpp``)

   - Owns the ``LocalFilter`` and a sink function that receives each ``FaultReport`` that passed
   - ``validate_filter_params()`` checks int64 parameter values before narrowing and replaces invalid ones
   - Built as the static library ``fault_reporter_core`` from ``cmake/fault_reporter_core.cmake``
     (plain CMake, no ament); the neutral types come from ``ros2_medkit_fault_detection/fault_types.hpp``

   - Everything in the core links only the header-only ``ros2_medkit_fault_detection``; the ROS adapter
     (``FaultReporter``: parameters, ``ReportFault`` client) stays in ``fault_reporter_lib``

5. **DeliveryQueue** - ROS-free delivery policy (``core/delivery_queue.hpp``)

   - Holds the reports the manager has not answered, one queue per fault code
   - Decides which report to send when, and what to drop when the queue is full

6. **FaultTracker** - Internal state for per-fault-code tracking

   - Maintains vector of timestamps for recent reports
   - Expired timestamps are cleaned up on each ``should_forward()`` call

Usage
-----

Basic Example
~~~~~~~~~~~~~

.. code-block:: cpp

   #include "ros2_medkit_fault_reporter/fault_reporter.hpp"

   class MyNode : public rclcpp::Node {
    public:
     MyNode() : Node("my_node") {
       // Create reporter after node is fully constructed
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

Configuration
~~~~~~~~~~~~~

Parameters are loaded from the node's parameter server:

.. code-block:: yaml

   my_node:
     ros__parameters:
       fault_reporter:
         local_filtering:
           enabled: true
           default_threshold: 3
           default_window_sec: 10.0
           bypass_severity: 2
         delivery:
           ack_timeout_sec: 0.5
           max_backoff_sec: 5.0
           max_attempts: 0
           max_pending: 1024
           reply_queue_depth: 100

Plain-CMake Build
~~~~~~~~~~~~~~~~~

``cmake/fault_reporter_core.cmake`` builds the core with plain CMake (CMake 3.16, C++17, no ament) as the
target ``fault_reporter_core``. The ament build includes it, and so does
``scripts/check_cores_without_ros``. The file finds ``fault_types.hpp`` at
``../ros2_medkit_fault_detection/include``, so the package directories must stay side by side. The
target is not installed or exported, and the core needs no library besides the standard library. The
ROS adapter passes a ``ReportSink`` that sends each report to the fault manager. The check passes a
counting sink.

Design Decisions
----------------

Local Filtering Rationale
~~~~~~~~~~~~~~~~~~~~~~~~~

Local filtering is enabled by default to address common scenarios where sensors
or subsystems may produce repeated fault reports in quick succession. Without
filtering, this could flood the central FaultManager and obscure other issues.

The default threshold of 3 reports within 10 seconds balances:

- **Noise reduction**: Transient single occurrences are filtered out
- **Responsiveness**: Persistent issues are reported within seconds
- **Safety**: High-severity faults (ERROR, CRITICAL) bypass filtering entirely

Confirmed Delivery
~~~~~~~~~~~~~~~~~~

``report()`` never blocks the calling node. It queues the report and returns. The reporter keeps the
report until the manager answers it.

``core::DeliveryQueue`` holds the policy and has no ROS, no clock and no lock. ``FaultReporter`` gives
it the time and the result of ``service_is_ready()``, sends the requests it returns and hands it the
answers. A timer drives it while reports wait. Its period is half of ``ack_timeout_sec``, at most
0.5 s, so a long ``ack_timeout_sec`` does not delay noticing the manager.

While the service is not visible nothing is sent and no attempt is counted. When it appears, the first
report of each fault code goes out after a random time in [``ack_timeout_sec``, 2 x
``ack_timeout_sec``]. The random part keeps the reporters of a system from sending at the same moment.
The fixed part gives the manager time to discover them: it can take a request before it has matched the
client's response reader, its answer is lost then, and the resend counts twice. A request in flight
when the service vanished is lost: the client forgets it and the report is sent again the same way,
without counting that attempt.

A visible manager that does not answer gets the report again. The wait before resend n is random in
[``ack_timeout_sec``, max(``ack_timeout_sec``, min(``max_backoff_sec``, ``ack_timeout_sec`` x
2\ :sup:`n-1`))]. The lower limit is not 0: a resend a few milliseconds after a send crosses the answer,
and the manager counts that copy as a second event. ``max_attempts`` above 0 drops the report after
that many attempts, with a warning. The client keeps the requests of the last 4 attempts of a report,
and the first answer to any of them counts: a manager that needs longer than one wait to answer still
gets the next report. All of them are removed from the client when the report leaves the queue. An
answer ``accepted=false`` drops the report at once, with a warning: the manager decides a commit of
unknown outcome itself, so a resend adds nothing.

Per fault code the reports form a queue and only the front is in flight, so the manager receives the
events of one code in the order they were reported. At most ``max_pending`` reports wait, all codes
together. Past that the code with the most waiting reports, the new one included, gives up its oldest
repeat: an entry whose successor has the same event type and severity, never the front. The successor
holds the current description, and the order of FAILED and PASSED stays. The new report is dropped only
when no code has a repeat. It is a safety net for a queue that a well configured system does not fill.

The client holds ``reply_queue_depth`` requests and responses, 100 by default, where the default
service QoS holds 10: one reporter has a request in flight for each of its fault codes, and the
answers wait in the client until the node is spun. The responses include answers to every other
client of the service, which the client drops when it reads them. If more requests wait for the
manager, or more answers arrive while the node is not spun, the oldest are dropped. Their reports
are sent again. The default equals the manager's default
``report_fault_queue_depth``, the most reports it answers at once after a write stall.

Responses and retries are processed when the node is spun. Every constructor puts the retry timer on
the node; without a timers interface it goes to the node's default callback group. If the manager
answers later than ``ack_timeout_sec``, or a response is lost, the report
is sent again. The manager merges a copy into this reporter's newest request of the same fault code
while that answer is not sent yet and no ClearFault of the code came after it: then it counts once.
A copy that arrives after the answer was sent, crosses a ClearFault, or follows a different report
of the same code counts again, and a repeated FAILED moves the manager's debounce.

A destroyed reporter leaves its pending reports to its delivery, which the ROS context holds until
the last one is confirmed or dropped. The reports of a destroyed reporter are kept only while all
reports held in the context fit its own ``max_pending``; of the rest its repeats go first, then whole
codes. The nodes of one context can have different settings: reports held before are not dropped for a
smaller ``max_pending``. When the context shuts down, the reports still waiting are dropped with one
warning per fault code.

Thread Safety
~~~~~~~~~~~~~

``LocalFilter`` is protected by a mutex to support nodes that may call
``report()`` from multiple threads (e.g., different callback groups or timers).
The service client from ``rclcpp`` is also thread-safe.

Integration with FaultManager
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The FaultReporter is designed as a thin client to the FaultManager node:

- **Decoupled**: FaultReporter only depends on ``ros2_medkit_msgs`` and ``ros2_medkit_fault_detection``, not the manager
- **Lightweight**: Nodes get simple API without pulling in server-side code
- **Flexible**: Service name is configurable for custom deployments
