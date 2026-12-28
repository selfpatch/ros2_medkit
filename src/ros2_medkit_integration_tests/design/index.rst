ros2_medkit_integration_tests
==============================

This section contains design documentation for the ros2_medkit_integration_tests package.

Overview
--------

The integration tests package validates the ros2_medkit system end-to-end by launching
real ROS 2 nodes and exercising the gateway's HTTP API. Tests are split into two categories:

- **Feature tests** validate individual API capabilities in isolation
- **Scenario tests** exercise multi-step workflows that cross multiple features

A shared Python library (``ros2_medkit_test_utils``) provides a base test case,
launch description factories, and assertion helpers.

Architecture
------------

The following diagram shows the test infrastructure and how it relates to the
system under test.

.. plantuml::
   :caption: Integration Test Architecture

   @startuml integration_test_architecture

   skinparam linetype ortho
   skinparam classAttributeIconSize 0

   title Integration Tests - Architecture

   package "Test Infrastructure" {
       class GatewayTestCase {
           +BASE_URL: str
           +MIN_EXPECTED_APPS: int
           +REQUIRED_APPS: set
           +REQUIRED_AREAS: set
           --
           +setUp(): wait for discovery
           +get_json(path): dict
           +delete_request(path): Response
           +assert_entity_exists()
           +wait_for_fault()
           +wait_for_operation()
           +create_execution()
       }

       class "launch_helpers" {
           +DEMO_NODE_REGISTRY: dict
           +create_test_launch(): (LaunchDescription, dict)
           +create_gateway_node(): Node
           +create_fault_manager_node(): Node
           +create_demo_nodes(): list[Node]
       }
   }

   package "Feature Tests" {
       class "test_data_read" as tdr
       class "test_operations_api" as top
       class "test_faults_api" as tfa
       class "..." as etc1
   }

   package "Scenario Tests" {
       class "test_scenario_action_lifecycle" as tsal
       class "test_scenario_fault_lifecycle" as tsfl
       class "test_scenario_discovery_hybrid" as tsdh
       class "..." as etc2
   }

   package "System Under Test" {
       class "gateway_node\n(HTTP API)" as gw
       class "fault_manager_node" as fm
   }

   package "Demo Nodes" {
       class "temp_sensor" as ts
       class "lidar_sensor" as ls
       class "long_calibration" as lc
       class "..." as etc3
   }

   tdr -down-|> GatewayTestCase
   top -down-|> GatewayTestCase
   tfa -down-|> GatewayTestCase
   tsal -down-|> GatewayTestCase
   tsfl -down-|> GatewayTestCase
   tsdh -down-|> GatewayTestCase

   GatewayTestCase ..> gw : HTTP requests
   "launch_helpers" ..> gw : launches
   "launch_helpers" ..> fm : launches
   "launch_helpers" ..> ts : launches
   "launch_helpers" ..> ls : launches
   "launch_helpers" ..> lc : launches

   gw <..> ts : ROS 2 topics
   gw <..> ls : ROS 2 topics
   gw <..> lc : ROS 2 actions
   fm <.. ls : fault reports

   @enduml

Test Categories
---------------

Feature Tests
~~~~~~~~~~~~~

Feature tests (``test/features/``) validate individual API capabilities. Each test file
focuses on one area of functionality and launches only the nodes it needs.

.. list-table:: Feature Tests
   :header-rows: 1
   :widths: 30 70

   * - Test File
     - Description
   * - ``test_data_read``
     - GET /data endpoints for topic sampling
   * - ``test_data_write``
     - PUT /data endpoints for publishing to topics
   * - ``test_operations_api``
     - Service and action operation discovery
   * - ``test_faults_api``
     - Fault listing, filtering, and deletion
   * - ``test_entity_listing``
     - Entity collection endpoints (areas, components, apps)
   * - ``test_entity_routing``
     - Nested entity routing (areas/components/apps)
   * - ``test_hateoas``
     - HATEOAS links and capabilities
   * - ``test_configuration_api``
     - ROS 2 parameter read/write via REST
   * - ``test_sse``
     - Server-Sent Events fault stream
   * - ``test_health``
     - Health check endpoint
   * - ``test_cors``
     - CORS header handling
   * - ``test_auth``
     - JWT authentication and RBAC
   * - ``test_tls``
     - HTTPS/TLS endpoint
   * - ``test_bulk_data_api``
     - Bulk data upload/download
   * - ``test_snapshots_api``
     - Rosbag snapshot capture
   * - ``test_discovery_heuristic``
     - Heuristic app naming from node graph
   * - ``test_role_lists_defaults``
     - Without role lists the built-in table alone decides, and every list set to ``/**`` lets through what no lists let through
   * - ``test_role_lists_startup``
     - Each role list rule that stops the gateway at start, and configurations that start
   * - ``test_role_lists_access``
     - Per-role lists decide which routes a role reaches, checked against every registered route
   * - ``test_role_lists_families``
     - Family entries, inheritance and the write-needs-read rule, checked against every registered route
   * - ``test_role_lists_order``
     - Entry order and repetition change nothing; removing a key restores access
   * - ``test_role_lists_wildcards``
     - The two entity wildcards, ``/**/<family>`` and ``/*/*/<family>``, allow the same routes
   * - ``test_role_lists_resources``
     - Entries that name one resource: the address of every route under four bindings, spellings, ``*`` across ``/``, collection list, entity and entity list
   * - ``test_role_lists_trailing_slash``
     - A path with a trailing ``/`` is authorized like the same path without it, for every role and level
   * - ``test_role_lists_entities``
     - Entity entries, the entity tree, aggregated addresses, write-needs-read and data bound to the entity; resource entries on topics, parameters and member-prefixed ids, and a topic that appears later
   * - ``test_role_lists_member_split``
     - ``<member>:<item>`` read as the family's handler reads it: a parameter named after the component's own ID, the component's own ID as an operation member half, and an entry without a member half against the item half
   * - ``test_role_lists_forwarded_errors``
     - A forwarded error of a collection the role holds in part, as a JSON object, a JSON array and an HTML page from a peer in the test process: status kept, fixed JSON body
   * - ``test_role_lists_churn``
     - Entities that appear and vanish, as seen through the lists, the view and ``/docs``; a peer id that collides with a local one
   * - ``test_role_lists_aggregation``
     - A refused request is not forwarded; narrowed data through a component and a remote app; a resource named like the peer prefix; with the flag, a remote entity's detail, relation list and collection lists, and a list merged from the peer, filtered here; the members of a shared area asked one by one and qualified (also one whose own id starts with the peer prefix), relation items renamed in ``id`` and ``href`` only, a renamed app's data value that spells the peer's address of the app kept as sent, forwarded fault counts, a peer fault named like a local app, plugin bodies behind a peer
   * - ``test_hide_inaccessible_surfaces``
     - With ``auth.hide_inaccessible``: entity lists, relation lists, capabilities and member fields show only what the role sees; every listed element is readable and every readable one is listed; the walk from the area list to a granted app; flag off and default roles unchanged
   * - ``test_hide_inaccessible_unchanged``
     - With ``auth.hide_inaccessible``: what the flag leaves as it is still names entities outside the role's view: ``depends-on`` and ``is-located-on`` references, a fault's ``reporting_sources``, the entity of a global fault stream frame and lifecycle action links
   * - ``test_hide_inaccessible_lists``
     - With ``auth.hide_inaccessible``: ``data``, ``operations``, ``configurations`` and ``faults`` lists, the parameter copy and member fields, an unnamed member that is not asked, plugin lists with and without an ID field, a parameter declared later, plugin errors and list metadata scrubbed for a partial holder, operation ids with an ``executions`` segment, ``component_count`` with external components and with an explicit ``external: false`` app, the bulk reset outcome, the technician; listed if and only if readable on components of several members, plugin lists, the executions of an action and the lists of a narrowed configurator that inherits from two weaker roles; a bare wildcard on a component of several members lists what it matches in each member
   * - ``test_hide_inaccessible_docs``
     - With ``auth.hide_inaccessible``: entity and resource ``/docs`` hold what the role may read and call, the main ``/docs`` the operations it can call somewhere (no plugin route); every template a role passed on the fixture is documented to it; with the flag off every role gets admin's document, with it on admin gets the flag-off document and a role at its default lists keeps what its level can call; two roles in both orders, and a burst past the cache bound, each judged within one cache generation
   * - ``test_hide_inaccessible_whole_view``
     - With ``auth.hide_inaccessible``: every route on every address of a tree with a plugin and a peer, searched field by field for names outside each role's view
   * - ``test_hide_inaccessible_example``
     - The three-level example of the authentication tutorial, read from the page, starts and each client can do what the text says and is refused what it says
   * - ``test_hide_inaccessible_scale``
     - Parameter service calls counted at the node (an unnamed member is not queried), and the viewer's list within 1.5 times admin's, at 300 parameters with 30 entries and at 2000 with 800
   * - ``test_hide_inaccessible_deep_tree``
     - The viewer's app list, component list and the relation list of the deepest component within 1.5 times admin's, on an area chain and a component chain eight levels each with a thousand apps below them
   * - ``test_role_lists_runtime_only``
     - Entity entries in ``runtime_only``: host component on and off, area entry, warnings

Scenario Tests
~~~~~~~~~~~~~~

Scenario tests (``test/scenarios/``) exercise end-to-end workflows. Tests within a
scenario are numbered (``test_01_``, ``test_02_``, ...) and execute in order.

.. list-table:: Scenario Tests
   :header-rows: 1
   :widths: 30 70

   * - Test File
     - Description
   * - ``test_scenario_action_lifecycle``
     - Create, poll, cancel, list action executions
   * - ``test_scenario_fault_lifecycle``
     - Fault appearance, bulk delete, single delete
   * - ``test_scenario_fault_inspection``
     - Fault details, snapshots, rosbag download
   * - ``test_scenario_discovery_hybrid``
     - Hybrid discovery mode with manifest + runtime
   * - ``test_scenario_discovery_manifest``
     - Manifest-only discovery mode validation
   * - ``test_scenario_config_management``
     - Parameter read/write/restore workflow
   * - ``test_scenario_data_publish_verify``
     - Publish data and verify topic updates
   * - ``test_scenario_subscriptions``
     - Cyclic subscription CRUD and SSE delivery
   * - ``test_scenario_bulk_data_upload``
     - Upload file, list, download, delete
   * - ``test_scenario_bulk_data_download``
     - Rosbag snapshot download workflow

Demo Nodes
----------

Nine automotive-themed C++ demo nodes simulate a vehicle system. They are launched
by the test infrastructure and also available for manual testing via
``ros2 launch ros2_medkit_integration_tests demo_nodes.launch.py``.

Nodes use standard ROS 2 patterns: publishers with wall timers, service servers,
and action servers. All timer-based nodes cancel their timers in the destructor
to ensure clean shutdown.

Shared Test Library
-------------------

``ros2_medkit_test_utils`` is a Python package installed alongside the tests:

- **GatewayTestCase** -- ``unittest.TestCase`` subclass that waits for the gateway
  to discover expected apps/areas before running tests, provides HTTP helper methods.
- **launch_helpers** -- Factory functions (``create_test_launch``, ``create_gateway_node``,
  ``create_demo_nodes``) that replace ~500 lines of inline launch boilerplate.
- **constants** -- Default port, timeout values.
- **coverage** -- ``GCOV_PREFIX`` environment helpers for CI code coverage collection.

Design Decisions
----------------

Test Split: Features vs Scenarios
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Tests are split into features (isolated, parallel-safe) and scenarios (ordered,
workflow-driven) to enable faster CI runs for focused feature validation while
still exercising realistic end-to-end workflows.

Shared Launch Helpers
~~~~~~~~~~~~~~~~~~~~~

The ``create_test_launch()`` factory replaced ~500 lines of duplicated launch
description boilerplate across 24+ test files. Each test file now has a 3-5 line
``generate_test_description()`` function.

Self-Contained Scenario Steps
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Each scenario test step creates its own resources (goals, faults, subscriptions)
rather than sharing state between tests. This eliminates race conditions like the
concurrent-goal issue in the original monolithic test file (GitHub #222).
