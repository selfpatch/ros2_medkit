# Medkit benchmarks

What does ros2_medkit cost on a robot of your size? This harness runs the gateway and the
fault manager, built from this repository tree, against a generated ROS 2 graph of the size
you set, and measures them. It answers:

- How much memory and CPU do the gateway and the fault manager take, each and together?
- Does Medkit delay time-critical nodes on the same machine?
- How many HTTP clients does the gateway serve, and at what latency?
- What does a burst of faults with recordings cost in memory, CPU and disk?
- Does memory grow over a long run, and where?
- How does the cost grow with the size of the graph, and which gateway setting costs the most?

Every number comes with the method that produced it and the host it was measured on: numbers
are per host and per build, so run it on the machine you care about.

## Quick start

You need Docker with Compose v2 and Python 3.10 or newer. From the repository root:

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r benchmarks/requirements.txt
python -m benchmarks.benchmark quick --preset nodes50
```

The first run builds the benchmark image from this tree (a full build of every package, so
allow some time); later runs reuse it until `src/` changes. `quick` then runs a short set of
lanes and writes `benchmarks/results/<timestamp>/report.md`. The report has one section per
question, each with a plain sentence, the number, the method and the host it ran on. Every
lane also writes its own report, chart and `summary.json` in a folder next to it.

| Question | Lane that answers it | `quick` run |
|---|---|---|
| Memory and CPU of the gateway and the fault manager | `footprint` | 2 repeats of 30 s |
| Delay of time-critical nodes | `jitter` | 30 s per scenario |
| HTTP clients and latency | `load` | 30 s per level (idle, 8 clients, 32 clients) |
| Cost of a burst of faults with recordings | `fault`, `disk` | 4 faults with a rosbag, 30 s window |
| Memory growth | `churn` | 90 s on a static and on a changing graph |

`quick` exits 1 when a question could not be answered, and says which. A 90 s window only
screens for growth: run `heap` for 30 minutes or more for a leak verdict. Run it on an idle
machine. The harness warns when the host load exceeds the core count, and `--strict` aborts.

## Describe your robot

The graph is synthetic: plain publishers, services and parameters on generated nodes. Set its
size with options, or take a preset named by its node count:

| Option | Meaning | Default |
|---|---|---|
| `--preset nodes10`, `nodes50`, `nodes100`, `nodes200` | Node count (the sizes the `scaling` lane sweeps) | none |
| `--entities` | Nodes | 10 |
| `--topics-per-node` | Publishers per node | 2 |
| `--services-per-node` | Services per node | 1 |
| `--params-per-node` | Parameters per node | 3 |
| `--msg-types` | Distinct message types across the topics | 3 |
| `--msg-rate-hz` | Publish rate of every topic | 2.0 |

An explicit option overrides the preset. `quick`, `footprint`, `load` and `churn` take them:

```bash
python -m benchmarks.benchmark footprint --preset nodes100 --msg-rate-hz 10 --topics-per-node 8
```

The synthetic graph uses plain publishers and subscribers, so it under-states the per-entity
cost of a heavy real graph. Set the size to your robot's real node, topic, service and
parameter counts (`ros2 node list`, `ros2 topic list`, `ros2 service list`) and treat the
result as an estimate.

## Lanes

| Command | What it does |
|---|---|
| `quick` | A short run of `footprint`, `load`, `fault`, `disk`, `jitter` and `churn`, and one `report.md` that answers the questions above. |
| `footprint` | Steady-state memory and CPU on the synthetic graph, repeated. |
| `scaling` | Footprint vs graph size; fits the growth curve. |
| `sweep` | Footprint and CPU for each gateway config variant (one setting changed off the default). |
| `heap` | The gateway's USS over the window (from `/proc`) and, from heaptrack, its peak heap, the memory leaked at exit and the top allocation call-sites. |
| `memcheck` | valgrind memcheck on a short controlled run: definitely/indirectly lost bytes. |
| `load` | Footprint, CPU, threads and request latency (p50/p95) under M concurrent HTTP clients (off/light/heavy). |
| `fault` | Snapshot-capture impact as a burst (peak memory/CPU, capture duration, recovery; for the fault manager the settle time and whether it retains the memory) vs fault count N, with and without rosbag. |
| `disk` | Installed size of the Medkit packages, fault store growth, bytes per captured fault, ROS log growth. |
| `jitter` | `cyclictest` scheduling latency alone and next to a loaded Medkit. |
| `churn` | Leak-under-graph-churn gate: gateway USS slope on a static graph vs a churning graph (nodes recycled, bounded count). PASS/FAIL, exits 1 if memory grows under churn. |
| `all` | `footprint`, `scaling`, `sweep`, `heap` and `fault`, and one combined report. |
| `compare`, `update-baseline` | Compare a run with a baseline of your own, or write one (see [Baselines](#baselines-and-compare)). |

`footprint`, `scaling` and `sweep` measure steady state; `load` adds an HTTP-client dimension
(and `--load light|heavy` composes onto `footprint`); `fault` measures a transient burst, not
steady state.

```bash
python -m benchmarks.benchmark all                                   # lanes + combined report
python -m benchmarks.benchmark footprint --duration 300 --repeats 5
python -m benchmarks.benchmark scaling --entities 10,50,100,200 --refresh-ms 1000,30000
python -m benchmarks.benchmark sweep --entities 50
python -m benchmarks.benchmark heap --duration 1800 --entities 50
python -m benchmarks.benchmark memcheck --entities 10
python -m benchmarks.benchmark load --preset nodes50
python -m benchmarks.benchmark fault --faults 1,2,4,8,16
python -m benchmarks.benchmark footprint --load heavy                # footprint under HTTP load
python -m benchmarks.benchmark disk
python -m benchmarks.benchmark jitter
python -m benchmarks.benchmark churn --entities 50 --duration 600
```

The heap and memcheck lanes use the same image: it is built with debug symbols.

## What it measures

| Metric | Meaning |
|---|---|
| **USS** (Unique Set Size) | Private memory of the process - the pages that would be freed if it exited. This is the honest per-process footprint and the primary memory metric here. |
| **PSS** (Proportional Set Size) | Private pages plus each shared page divided by the number of processes sharing it. Fairer than RSS when libraries are shared. |
| **RSS** (Resident Set Size) | All resident pages including shared libraries. Reported as an upper bound only. |
| **CPU-cores** | CPU-seconds consumed per wall-clock second. `1.0` means one core fully busy; can exceed 1 (the gateway is multi-threaded). Machine-independent. |
| **threads** | Thread count of the process. |
| **heap growth** | Allocated heap over time and per-call-site, from heaptrack. |

USS, PSS and RSS are read from `/proc/<pid>/smaps_rollup`; CPU is computed from the
`utime`+`stime` counters in `/proc/<pid>/stat`.

The `footprint`, `scaling`, `sweep`, `load`, `churn` and `fault` lanes also sample
`fault_manager_node` with the same metrics over the same window. `jitter` and `disk` run the
fault manager but report no `fm_*` numbers, and `attribute`, `heap` and `memcheck` profile
the gateway alone and do not start it. Reports show the gateway, the fault manager and their
**sum** (`USS sum`, `CPU sum`, `threads sum`); `summary.json` carries them as `fm_*` and
`sum_*` keys. The steady-state gate covers both processes: a rising fault manager makes
the repeat not-steady. The gateway's verdict does not depend on the fault manager settling
(`fm_steady` is separate). `sum_*` is the median over repeats of each repeat's gateway plus
fault manager value. A setup that starts a fault manager (`BENCH_FAULT_MANAGER` not `0`) and
does not find it makes the lane `partial`; a gateway sampled for less than 80% of the window
does too. The fault manager is found by its command line, not by name
(`pgrep -x` cannot match names over 15 characters, and `ros2 run` puts a launcher in
front of the node); the PID and command line of each sampled process are printed in the
report (footprint, fault, scaling, sweep and jitter) and stored in `run_metadata.json` under
`processes`.

The synthetic lanes start the fault manager next to the gateway at its default settings
(SQLite store). Set `BENCH_FAULT_MANAGER=0` to run the gateway alone. The fault manager is
itself an app the gateway lists, so with it a synthetic graph shows one entity more (13
instead of 12 for 10 nodes), which moves the "Discovered entities" axis of `scaling` and the
per-entity values. `run_metadata.json` records `setup` (substrate and whether the fault
manager was sampled) and `compare` refuses a baseline measured with a different setup.

## Method

The goal is numbers you can trust and compare, not a single reading.

1. **Process isolation.** Only the gateway and the fault manager are sampled (resolved
   inside their container), never the whole container.
2. **Warm-up gate, enforced.** Sampling starts only after the gateway has settled:
   entity discovery is stable across several refresh cycles *and* memory has stopped
   climbing. If a run does not converge within the timeout, it is **flagged
   not-steady and excluded from the steady-state median** - never silently reported
   as steady. The report shows how many repeats were steady (e.g. `4/5`). When
   **zero** repeats reach steady state, the aggregate falls back to all repeats and
   the result is marked `steady=no (0/N)` so the reader knows the numbers are
   unsettled, not that the run was dropped.
3. **Fixed-interval sampling.** During the measurement window the harness reads
   `/proc` at a fixed interval and computes per-sample CPU from consecutive counter
   deltas, so a CPU spike is visible rather than averaged away. The `samples` column
   is the steady-window count the statistics are actually computed from.
4. **Repeats and spread.** Each data point is several independent runs, each in a
   **fresh container**, to capture run-to-run variance. The report gives the median
   and the **IQR** (interquartile range - the spread of the middle 50% of runs).
   A difference smaller than the IQR is noise. A single repeat gives no spread, so
   the chart marks low-repeat and not-steady cells.
5. **Scaling by fit with a confidence interval.** The scaling lane fits a power law
   (`USS ~ entities^k`) and reports `k` with its 95% confidence interval. It claims
   super-linear only when the CI lower bound exceeds 1, sub-linear only when the CI
   upper bound is below 1, and otherwise says INDETERMINATE. Fewer than 3 points
   is always INDETERMINATE. With 3 or 4 points a verdict can still be CONFIRMED, and
   it is marked "indicative, few points": treat it as a hint, not a law. The fit is run per refresh rate, never pooled across configs. `--refresh-ms`
   sets the gateway's `refresh_interval_ms` for each group (default 30000, the
   gateway's own default).
6. **Graph check.** Before and after each window the harness checks that the synthetic graph
   process runs and that the gateway lists at least the requested node count; otherwise the
   cell fails. `--refresh-ms` must be inside the gateway's 100-60000 range and `--msg-rate-hz`
   above 0, or the CLI exits 2.
7. **Single DDS domain per cell.** The gateway and the generated graph run in **one**
   container, because the Docker bridge network does not forward DDS (the ROS 2
   transport) multicast discovery between containers - two containers would simply not
   see each other.
8. **Leak detection.** The `/proc` USS slope over a window is only a *screening*
   signal. Its confidence interval is corrected for autocorrelation (consecutive
   `/proc` samples are not independent, so a naive interval is too narrow). A
   positive slope **without** attributable heaptrack call-sites is reported as
   inconclusive (warmup/cache fill), not a leak. The authoritative test is the heap
   lane over a long run; valgrind memcheck gives a hard "definitely lost" verdict on
   a short controlled run.
9. **Reproducibility.** Every lane records the commit of the tree the image was built
   from (`gateway_sha` in `run_metadata.json`, with `-dirty` appended when the tree had
   uncommitted changes), the host CPU/RAM/allocator/kernel and the options used. To measure
   another commit, check it out and run there. The harness warns when host load exceeds the
   core count (and aborts with `--strict`), because footprint/CPU under contention is not
   comparable.

## Reading the results

Each run writes to `benchmarks/results/<timestamp>/<lane>/`:

- `report.md` - the table for that lane, with median and IQR
- `*.png` - the chart (scaling curve with fit, or per-config bars)
- `summary.json` - machine-readable numbers plus a one-line verdict
- `run_metadata.json` - host CPU and RAM, image, allocator, and tree commit, so
  two runs are comparable

`quick` and `all` also write one report for the whole run in the run folder. A lane's results
are not committed: the folder is gitignored.

- **footprint** - steady-state USS/PSS/CPU/threads of the gateway and the fault manager,
  median over repeats with not-steady repeats excluded.
- **scaling** - fits `USS ~ entities^k` and reports `k` with a 95% CI: **sub-linear** only
  when the CI upper bound is below 1, **super-linear** only when the lower bound exceeds 1,
  otherwise **INDETERMINATE**. The fit, not a single ratio, is the claim.
- **sweep** - footprint and CPU per config variant (`configs/overrides.yaml`); surfaces which
  single setting costs the most.
- **heap** / **memcheck** - the authoritative leak verdict. `heap` gives the USS series over
  the window, and heaptrack's peak heap, leaked-at-exit total and top call-sites (heaptrack's
  own memory is why the USS series is read without it in `churn`). `memcheck` gives a hard
  "definitely lost" count. Both run the gateway alone. A failed `heap` run exits 1.
- **load** - footprint, CPU, threads and p50/p95 request latency under M concurrent HTTP
  clients (light: 8 clients, 5 requests/s each; heavy: 32 clients, 10 requests/s each and 4
  event streams); the thread count, not latency, is the efficiency signal. A response with
  status 400 or above counts as an error (`error_count`, `error_rate` per level). The benchmark
  gateway runs with `sse.max_clients` and `server.http_thread_pool_size` raised to hold the 4
  streams; a level that held fewer open is `partial`.
- **fault** - peak memory/CPU and recovery of snapshot capture across a burst of N faults,
  with and without rosbag.
- **churn** - PASS/FAIL leak gate: USS slope on a static graph vs a churning one.

### disk

```bash
python -m benchmarks.benchmark disk --faults 0,10,100,1000 --occurrences 1,10,50
```

Each scenario is a fresh container, so one store never carries over. Faults are reported
at CRITICAL severity (they confirm at once) by `scaler/fault_flood.py`, from a source node
that publishes one `std_msgs/String` (`--payload-bytes`, default 1024), so every fault
captures a snapshot at the fault manager defaults. The flood waits for each capture to
reach the store, so the capture queue (default depth 16, `reject_newest`) never drops one.
A scenario in which a report was rejected, a capture did not reach the store or a clear
failed is `partial`; growth is never divided by a smaller count. `--window-s` is the
shortest time between a scenario's two probes: a row that takes longer is measured over its
own longer time, and the report lists it as `elapsed_s`.

| Section | What it measures |
|---|---|
| Installed size | `ros2_medkit*` directories of the install tree, per package and total: the full install as built (RelWithDebInfo, so it carries debug info and static libraries), the same with every ELF file and static library stripped, and the runtime set (without the integration-test and cmake packages, headers, static libraries and the OPC UA tool data), as built and stripped. The report lists the exclusions. |
| Distinct faults | Store growth for N distinct fault codes (default `0,10,100,1000`) over the same `--window-s` for every row, N=0 included, after the start-up log flush. Columns: `db used` (SQLite pages minus free pages, logical), the db file, the WAL and shm files, and `total on disk` (all store files). The fault manager enables WAL with no size limit or truncating checkpoint (`sqlite_fault_storage.cpp`, `PRAGMA journal_mode=WAL`), so the WAL keeps its high-water size while it runs and dominates small stores; the lane reports it instead of hiding it. Per-table bytes come from `dbstat` in the scenario JSON. |
| Occurrences | Reports of ONE code (default `1,10,50`) with the default `snapshots.recapture_cooldown_sec` (60) and with `0`. Each report is followed by a clear, so the next one is a new occurrence, and `snapshots.retain_on_clear` is on so the cleared occurrences keep their snapshots. With cooldown 0 the count passes `snapshots.max_per_fault` (default 10), so the store stops growing at the cap while the capture ids keep rising. A clear drops the code's cooldown entry in the fault manager, so both variants capture every occurrence. |
| Rosbag | Rosbag recording enabled (it is off by default; `storage_path` points to a directory the lane can measure), other settings default: bytes per fault when each fault gets its own recording and when a burst shares one. Recordings are the bag files in the rosbag directory (a shared burst recording counts once); the lane waits until the directory size stops changing. |
| Log growth | Growth of the ROS log directory (`~/.ros/log`) over each scenario's window. The probe waits until the log size is steady (the start-up flush is over), so the idle row is a rate, not the flush. |

Fault store defaults used (`docs/config/fault-manager.rst`): `storage_type`
`sqlite` at `/var/lib/ros2_medkit/faults.db`, `snapshots.max_per_fault` 10,
`snapshots.recapture_cooldown_sec` 60, `near_miss.max_per_fault` 200,
`rosbag.max_bags_per_fault` 1, `rosbag.max_total_storage_mb` 500.

### jitter

```bash
python -m benchmarks.benchmark jitter --duration 120 --repeats 3
```

Runs `cyclictest` (rt-tests) in a container in three scenarios: alone (baseline); with the
load drivers and no Medkit (the cost of the harness itself); and next to Medkit (gateway and
fault manager) under the same load. The load is repeated bursts of `--burst` faults
(`ros2 service call` processes) and the heavy HTTP client load of the `load` lane, for the
whole run. In the second row a stand-in (`scaler/standin.py`) answers the HTTP requests and
accepts the fault reports at once, so both rows issue the same requests. The lane is `partial`
when the two rows' HTTP request rate or number of fault bursts differ by more than 25% (bursts:
or one burst), a fault is rejected, or more than 5% of the HTTP requests fail. The load counts
only work inside the cyclictest window: a burst counts when it starts and ends inside it, and
HTTP requests are the difference of two progress reads at the window's edges (the window may
include up to 1.5 s of polling lag at its end). An invalid cyclictest CPU, or a container
with one CPU, is refused before cyclictest starts. Compare the second and third rows to see
what Medkit adds beyond the drivers. The drivers are pinned (`taskset`) to every CPU except
cyclictest's; the CPUs are in the report and in `run_metadata.json` (`affinity`). The report
counts the bursts, the faults the fault manager accepted and the HTTP requests and errors of
each loaded window. The fault manager runs with the in-memory store (`storage_type: memory`),
so no SQLite writes happen in this lane. Fixed parameters (also printed in the report):

```
cyclictest -m -p 80 -i 1000 -t 1 -a <cpu> -h 2000 -q -D <duration>s
```

`-m` locks memory, `-p 80` is `SCHED_FIFO` priority 80, `-i 1000` a 1 ms wake-up interval,
one thread pinned to `--cpu` (default 2), `-h 2000` a 2000 us histogram. The report gives
min, avg, p99 and max latency per run. p99 comes from the histogram; samples above the
range are counted as `overflow`, and a p99 that falls in the overflow is printed as
`>=2000`. The container gets `SYS_NICE` and an `rtprio` ulimit so `SCHED_FIFO` works, and
`IPC_LOCK` with an unlimited `memlock` ulimit so `-m` can lock memory.

The report records the kernel and whether it is PREEMPT_RT (`run_metadata.json` keys
`kernel`, `kernel_version`, `preempt_rt`). When it is not, the report opens with a warning:
the numbers show the scheduling cost of Medkit on that host and do not represent a
real-time target. A container shares the host kernel, so a WSL2 or desktop kernel is not
real-time. Run the lane on an idle machine: host load is recorded, and a busy host moves
the baseline too.

### Extra plugin and extra process (footprint)

The footprint lane can run the gateway with more plugins and start one extra process in the
same container, so a plugin fed by a publisher can be measured:

```bash
python -m benchmarks.benchmark footprint --entities 10 --repeats 1 \
  --plugin topic_beacon=/ws/install/ros2_medkit_topic_beacon/lib/ros2_medkit_topic_beacon/libtopic_beacon_plugin.so \
  --plugin-param topic_beacon.allow_new_entities=true \
  --gateway-param discovery.mode=hybrid \
  --extra-cmd 'ros2 topic pub -r 2 /ros2_medkit/discovery ros2_medkit_msgs/msg/MedkitDiscoveryHint "{entity_id: bench_beacon}"' \
  --expect-entity bench_beacon
```

`--plugin NAME=PATH` and `--plugin-param NAME.KEY=VALUE` are repeatable (VALUE is read as
YAML), `--gateway-param KEY=VALUE` sets a gateway parameter, `--extra-cmd` is one command
line started in the container. `--expect-entity ID` checks after the window that the
gateway lists the entity; a missing one marks the run `partial`. `--end-cmd CMD` runs one
command in the container after the window and stores its output in `summary.json` and the
report. The sampled USS, CPU and threads of the gateway then include the plugin.

### A prebuilt image

`--image TAG` (before the lane name) runs the lanes from a prebuilt image instead of
building `ros2-medkit-benchmark:local`; compose does not build it. The image must hold the
harness at `/ws/benchmarks`, so derive it `FROM ros2-medkit-benchmark:local` under its own tag.

### Running on an arm64 host

`Dockerfile.benchmark` starts from the multi-arch base `ros:jazzy-ros-base`, which has an
arm64 manifest entry. Only the `deps` stage of `Dockerfile.benchmark` (apt and rosdep, up to
`All required rosdeps installed successfully`) was built for arm64, under emulation. The
compile stage was not built for arm64, and no lane has run on arm64 hardware. On an arm64
host the commands are expected to work unchanged:

```bash
uname -m                                   # aarch64
python -m benchmarks.benchmark footprint --repeats 3
python -m benchmarks.benchmark disk
python -m benchmarks.benchmark jitter
```

To check the build from another host, build the stage that holds the apt and rosdep
installs under emulation (needs `qemu-user-static` binfmt handlers):

```bash
docker buildx build --platform linux/arm64 --target deps \
  -f benchmarks/profiles/Dockerfile.benchmark .
```

The jitter lane needs a kernel with `SCHED_FIFO` available to containers; use a PREEMPT_RT
kernel on the board for numbers that represent a real-time target. CPU, `CLK_TCK` and the
allocator are read inside the container, so nothing is x86-specific.

## The image

`benchmarks/profiles/Dockerfile.benchmark` copies this repository's `src/` into the image
(the Docker build context is the repository root; `Dockerfile.benchmark.dockerignore` keeps
out what the image does not need) and builds every package with `RelWithDebInfo` and frame
pointers, so heaptrack and valgrind can attribute allocations. It installs `heaptrack`,
`valgrind` and `rt-tests`. The harness is copied last, to `/ws/benchmarks`. The tree commit is
passed as a build argument and written to `/ws/gateway_sha`.

## Baselines and compare

A baseline is the set of numbers one earlier run measured, and a run is compared with it to
catch a regression. A baseline belongs to the host it was measured on: `compare` refuses a
baseline from another host (different CPU model, core count or memory), a run taken under high
host load, and a run measured with a different setup (fault manager sampled or not). No
baseline ships with the repository, because none would apply to your machine. Make your own:

```bash
# 1. Run your lanes. Use --run-dir so several lanes land in ONE run folder - otherwise each
#    lane gets its own timestamp folder and a single `compare` only sees the most recent one.
python -m benchmarks.benchmark --run-dir base scaling --entities 10,50,100,200
python -m benchmarks.benchmark --run-dir base footprint --duration 300

# 2. Store that run as your baseline (written to benchmarks/baseline/<name>.json)
python -m benchmarks.benchmark update-baseline --run base --name mine

# 3. Later, on the same machine and another commit: run the same lanes and compare
python -m benchmarks.benchmark --run-dir new scaling --entities 10,50,100,200
python -m benchmarks.benchmark --run-dir new footprint --duration 300
python -m benchmarks.benchmark compare --run new --baseline benchmarks/baseline/mine.json
# exit 0 (OK/WARN), 1 (REGRESSION), 2 (host or setup mismatch, or high load on any lane)
```

A single lane can use `--run latest` (the most recent run folder). The `scaling.exponent`
verdict is baseline-relative: a REGRESSION fires when the new run's exponent 95% CI clears the
baseline's CI upper bound (statistically worse than baseline), not on an absolute `ci_lo > 1.0`
threshold. With no baseline scaling entry it falls back to flagging an absolute super-linear
run (`ci_lo > 1.0`) so a real regression is never dropped to N/A.

### Churn leak gate

Checks whether the gateway accumulates memory when the ROS graph keeps changing
(nodes/topics added and removed). It runs the synthetic gateway twice - against a
static graph (control) and a churning graph with a bounded node count - and
compares the steady-window USS slope. Self-contained PASS/FAIL, no baseline file:

```bash
python -m benchmarks.benchmark churn --entities 50 --duration 600
# PASS: churn USS slope stays at the static (flat) level
# LEAK: churn USS slope is well above static (exit code 1)
```

Use it to validate a fix: a gateway that frees what it rebuilds on each graph
change keeps the churn slope at the static level, so the lane flips from LEAK to
PASS. It measures USS without heaptrack (heaptrack's own memory would inflate the
reading). Tune the churn rate with `--churn-sec` and `--churn-count`.

## Troubleshooting

- `all predefined address pools have been fully subnetted`: every run creates a Docker network,
  and a host with many networks has none left. Create one network with a free subnet and name
  it for the run:

  ```bash
  docker network create --subnet 10.251.77.0/24 medkit-bench
  BENCH_NETWORK=medkit-bench BENCH_NETWORK_EXTERNAL=true python -m benchmarks.benchmark quick
  ```

## Tests

The harness's own tests (statistics, parsers, compare rules) need no Docker:

```bash
python -m pytest benchmarks/tests
```

They run in CI on every change under `benchmarks/`. The lanes themselves are not run in CI: they
need Docker and a quiet host.

## Limitations

- Numbers are per host; compare runs on the same machine.
- The synthetic graph uses plain publishers/subscribers/services, so it under-states the
  per-entity cost of a heavy real graph.
- The `fault` lane reports faults sequentially, so each gets its own rosbag; measuring the
  single-writer rosbag contention needs parallel fault reporting.

DooD note: probing the gateway goes through `docker exec` (not the published port),
so the harness works under docker-out-of-docker as well as plain Docker.
