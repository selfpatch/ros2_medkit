# AGENTS.md

Notes for coding agents that work on ros2_medkit, and for the people who run them.
[`CONTRIBUTING.md`](CONTRIBUTING.md) has the full workflow. This file covers what agents
usually get wrong here.

Using an agent is fine. You are still the author: read the whole diff before you open a pull
request, and be ready to explain every line of it.

## This code runs on a robot

The gateway has a REST API, but it is not a web service. It runs on the robot's own computer,
often a small ARM board, next to navigation, perception and control. Its clients are a few
people and tools, not the public internet. Every byte and every CPU cycle it takes is taken
from the robot.

- **Everything that grows has a limit** and a rule for what goes first: maps keyed by fault
  code, topic, node or client, queues, tables, files. The limit also covers the strings inside
  an entry and any helper table next to the main one.
- **Nothing slow runs in a ROS callback or under a lock that a callback needs.** The fault
  manager has one executor thread. While a callback waits for a disk or a network, no fault
  is recorded and no service answers, and the gateway gives up after 5 seconds.
- **Thread pools are small on purpose** and do not follow the number of cores: 6 HTTP workers and
  2 executor threads by default. A handler that waits holds a worker, so make the wait shorter or
  answer 503 before you think about more threads. The HTTP pool has to cover
  `sse.max_clients + data_provider.cold_wait_cap`, so a change to one of them changes the pool too.
- **When nothing changes, nothing happens.** No rebuild of the graph on every request, no log
  line on every pass, no database write that stores what is already there. Repeated writes wear
  out an SD card.
- **The robot works alone.** It may have no internet, it loses power without a warning, and its wall
  clock can jump. Measure durations with `steady_clock`. Do not add a dependency on an external
  cache, a broker or a cloud service.

[Subscription architecture](src/ros2_medkit_gateway/design/ros2_subscription_architecture.rst),
[entity cache](src/ros2_medkit_gateway/design/entity_cache_architecture.rst) and
[thread pools](docs/config/server.rst) show how the existing code does this.

## Before you write code

1. Search the open issues and pull requests. Somebody may already be working on it.
2. Open an issue before a large refactor or a breaking change.
3. Reproduce a bug before you fix it. Then write a test that fails because of it and passes with
   the fix.
4. Keep one problem per pull request and the smallest diff that solves it. Leave out cleanups of
   other code, parameters nobody asked for, and wrappers or compatibility layers for callers that
   do not exist.
5. Read the function you call instead of guessing what it does. rclcpp and the DDS
   implementations behave differently on Humble, Jazzy and Lyrical, and all three are supported.

## Where things go

- **Gateway core** has no ROS includes: `src/core/`, `src/http/`, `src/openapi/`, `src/aggregation/`
  and their headers (`check_core_purity.sh` has the full list). ROS code goes into `src/ros2/`
  and `src/ros2_common/`. The fault manager has a core without ROS too, in its own `src/core/`.
- **A new endpoint** follows
  ["Adding a New Endpoint (Full Checklist)"](src/ros2_medkit_gateway/design/dto_contract.rst).
  Handlers are typed: they return `http::Result<T>` and the framework writes the response. Check
  that the entity type has the collection with `validate_collection_access_typed()`. If apps and
  components both have the resource, register the route for both. Tests of SOVD endpoints carry
  `@verifies REQ_INTEROP_...`.
- **Errors** in the gateway are `tl::expected` values with codes from `core/http/error_codes.hpp`, and
  our own codes start with `x-medkit-`. Storage in the fault manager throws, and `guarded_service`
  turns that into a failed response.
- **Messages and services** in `ros2_medkit_msgs`: a new field changes the type hash. A client that
  was not rebuilt then stops working without an error ([details](docs/api/messages.rst)). Do not
  change `ReportFault`, because every node that reports faults uses it. Any other change needs a
  changelog entry.
- **Subscriptions** in the gateway go through `Ros2SubscriptionSlot`. In the fault manager, hold
  `node_ops_mutex_` both when you create one and when you destroy it. Destroy a subscription before
  the members that its callback uses.
- **Fault storage** has three backends: memory, SQLite and PostgreSQL. A change in behaviour goes
  into all three, with a test for each.
- **Plugins** can be built outside this repository. A change to a type or a virtual function that
  they see needs a higher `PLUGIN_API_VERSION`.
- **CMake** uses `medkit_target_dependencies()` and the `medkit_find_*()` helpers, and tests are
  registered with `medkit_add_gtest()`, `medkit_add_gmock()`, `medkit_add_pytest_test()` or
  `medkit_add_launch_test()`.
- **Docs are part of the change**: `docs/api/` for endpoints, `docs/config/` for parameters, the
  package's `design/` for architecture.

## Build and test

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
./scripts/test.sh              # unit tests
./scripts/test.sh lint         # fast linters, without clang-tidy
./scripts/test.sh tidy         # clang-tidy, slow
./scripts/test.sh integ        # integration tests
./scripts/test.sh <test_name>  # one test
pre-commit run --all-files
```

These commands do not compile the PostgreSQL storage. Build it with
`--packages-select ros2_medkit_fault_manager --cmake-args -DPOSTGRES_SUPPORT=ON`. Its tests need a
database in `ROS2_MEDKIT_TEST_PG_CONN`.

Tests wait for an event with `wait_until`, not for a fixed time. Integration tests of the REST API of
one gateway extend `GatewayTestCase`, and a test of an endpoint also covers its errors, such as an
unknown entity or an invalid parameter. Do not skip a failing test and do not loosen its assertion to
make it pass.

If you could not build or run something, write in the pull request what you did not run.

## The pull request

Fill in the template. A maintainer needs four things: the problem, the cause, what you changed, and
what you ran with what you saw. Use short, plain sentences, and hyphens instead of em dashes. Leave
out what the diff already shows, and do not claim a test you did not run.

Before you open it, review your own diff with
[`.claude/skills/medkit-review/SKILL.md`](.claude/skills/medkit-review/SKILL.md). It is a plain text
file, so any agent can follow it. Use the same file when you review somebody else's pull request.
