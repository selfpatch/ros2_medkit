# ros2_medkit_log_bridge

Drop-in bridge that promotes ROS 2 `/rosout` log entries to structured medkit
faults, attributing each fault to the node that logged it. No changes to the
user's nodes are required.

It is a compatibility adapter, the same category as
`ros2_medkit_diagnostic_bridge`. Native `ros2_medkit_fault_reporter`
instrumentation stays the canonical path for code you control; this bridge is
the fallback for nodes that only log.

## What it does

Subscribes to `/rosout` (`rcl_interfaces/msg/Log`) and forwards entries at or
above a severity floor to the FaultManager:

| Log level | medkit severity |
|-----------|-----------------|
| DEBUG (10) / INFO (20) | dropped |
| WARN (30) | `SEVERITY_WARN` |
| ERROR (40) | `SEVERITY_ERROR` |
| FATAL (50) | `SEVERITY_CRITICAL` |

- `source_id` of each fault is the originating node's fully-qualified name,
  found in the ROS graph (see [Namespaced nodes](#namespaced-nodes)). When no
  node in the graph matches, it is derived from `Log.name` by taking the first
  dotted segment (a `Log.name` may carry a sub-logger suffix, e.g.
  `controller_manager.resource_manager`, and node names cannot contain `.`) and
  prefixing `/`, giving e.g. `/controller_manager`. The gateway discovers entities by node FQN, so this is
  the form that lets a fault (and its snapshots / rosbag) associate with the
  entity in the SOVD tree. Each node gets its own per-node `FaultReporter` and
  therefore its own client-side debounce.
- `fault_code` is auto-generated as `<PREFIX>_<NODE>_<WORDS>_<HASH>`, for
  example `LOG_ROBOT3_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_e9897eb8`. `<HASH>` is a fixed
  FNV-1a 32-bit digest (8 lowercase hex) of a normalized message template
  (numbers and punctuation, slashes included, become separators; isolated single
  ASCII letters dropped; the letters of path words and hex values are kept) so the
  same logical message maps to the same code across occurrences. Every character
  outside ASCII is kept as part of a word: letters (Japanese, Arabic, accented
  Latin...), so messages in any language get their own codes, and symbols too
  (`°`, `µ`, `±`, `→`): `Motor temperature 85°C exceeds limit` has the template
  `motor temperature °c exceeds limit`. Only ASCII letters are lowercased. `<NODE>` is the
  upper-snake of `source_id`. `<WORDS>` are the leading words of the message,
  normalized the same way, in upper case, so a reader sees what went wrong
  without opening the fault. They are whole words only, and only words made of
  ASCII letters: a word with any other character is skipped, so a message in
  another script has no `<WORDS>` and keeps `<PREFIX>_<NODE>_<HASH>`. One
  difference from the template: an apostrophe (`'` or `’`) with at least two
  letters before it and a letter after it joins them, so `Can't accept new action goals` gives `CANT_ACCEPT_...`. The
  template splits it into `can t` and drops the lone `t`, which would read
  `CAN_ACCEPT`, the opposite. A lone letter before it is not joined: `Host A's
  link is down` and `Host B's link is down` keep one code. So occurrences of one
  message keep one code, as before, and the only messages that shared a code and
  no longer do differ in a contraction ending in one letter (`can't` and `can`).
  The 8-hex hash is never truncated. Within
  the 64-char cap the node part comes first (trimmed only when it alone does not
  fit), and the words fill what is left, stopping before the first word that
  does not fit; a long node name therefore gets fewer words or none.
  With words in the code, a fault manager pattern with `*` on both sides can
  match a log fault by its message: `*_COMM_*` matches
  `LOG_SERIAL_DRIVER_LOST_COMM_WITH_MOTOR_CONTROLLER_<HASH>`, so a hierarchical
  rule with `mute_symptoms` mutes it. `readable_codes: false` drops `<WORDS>` and
  gives the code of earlier releases for a message of ASCII characters. For a
  namespaced node it also needs `resolve_namespaced_nodes: false`. A message with a
  non-ASCII character gets a new code either way.

### Namespaced nodes

`Log.name` encodes a node's namespace with the same `.` separator as a
sub-logger suffix, so the two are indistinguishable from the string alone. The
first dotted segment is right for a non-namespaced node with a sub-logger but
collapses a namespaced node (`robot1.planner_server` -> `/robot1`) to its
namespace: the fault lands on `/robot1`, the node's entity does not show it,
and same-named nodes in different namespaces share one code.

So by default (`resolve_namespaced_nodes: true`) the bridge finds the node in
the ROS graph. It takes the longest dotted prefix of `Log.name` that is a node
in the graph: `robot1.planner_server.costmap` -> `/robot1/planner_server` when
that node is running. When no node matches (it has not been discovered yet, or
it already left the graph), the first-segment rule above applies. The node list
is reloaded after every graph change, and on a miss, at most once per second.
Logger names without a `.` are never looked up.

Only namespaced nodes get a different `source_id` and fault codes than with the
first-segment rule; faults already stored under the namespace keep their old
code. Set `resolve_namespaced_nodes: false` for the old rule and codes.

## Forwarding, the LocalFilter, and confirmation

Two independent debounces sit between a log line and a confirmed fault:

1. Per-node `FaultReporter` `LocalFilter` (client-side). WARN is held until
   `default_threshold` (3) occurrences within `default_window_sec` (10s).
   ERROR/FATAL have severity `>= bypass_severity` (2) and bypass the filter,
   forwarding immediately.
2. Bridge `report_cooldown_sec` cooldown, applied only to `ERROR`/`FATAL` (the
   levels that bypass the LocalFilter). It forwards the first occurrence of a
   `(fault_code, severity)` immediately and suppresses that same pair for
   `report_cooldown_sec` (default 5s, `0.0` disables), bounding a flood. `WARN`
   is never cooled here (that would starve its LocalFilter threshold counting),
   and keying on severity means a `WARN` never suppresses a same-message `ERROR`
   escalation.

Whether a forwarded fault then shows as `PREFAILED` (suspected) or `CONFIRMED`
is a separate, gateway-side decision driven by the FaultManager's
`confirmation_threshold` - not by this bridge and not by the client-side
LocalFilter. For visible-but-quiet WARNs, launch the FaultManager with a low
`confirmation_threshold` (or an entity threshold for `LOG_*` codes).

## Healing a fault whose line stopped (`heal_after_sec`, `heal_codes`)

A log line has no "back to normal" message, so by default a log fault never
receives a PASSED event and stays `CONFIRMED` until someone clears it, also
after the problem is gone. With `heal_after_sec` above `0`, the bridge reports
one PASSED for a fault code listed in `heal_codes` once its line has not been
logged for that many seconds:

- Only codes in `heal_codes` heal: exact codes, or patterns where `*` stands
  for any run of characters (`LOG_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_*`).
  With `readable_codes` on, a code holds the words of its line, so a pattern
  for one line keeps the node's other lines out; a node pattern such as
  `LOG_LIDAR_DRIVER_*` heals every line of that node, also a one-off ERROR.
  List only lines that
  repeat while their problem lasts. A line that goes quiet is not always a
  problem that is gone: an ERROR logged once (`Lost connection to lidar`, any
  `RCLCPP_ERROR_ONCE`) stops while the lidar is still gone, and a node that
  crashes stops logging altogether. Empty (default) heals nothing, also with
  `heal_after_sec` set.

- Every occurrence counts as "still there", also one the bridge cooldown or the
  reporter's LocalFilter holds back. Pick a window longer than the longest gap
  between two repeats of a problem that is still present (Nav2 repeats
  `Failed to make progress` every 10 s, so 30 s, not 5 s), else the fault heals
  between repeats and flaps.
- Each heal sends exactly one PASSED, past the reporter's LocalFilter
  (`FaultReporter::report_passed_unfiltered`), and clears the filter's counts
  for the code.
- The code's cooldown entry is dropped when it heals, so an ERROR or FATAL line
  that comes back is forwarded at once and confirms the fault again. A WARN
  line that comes back goes through the LocalFilter again and is held until
  `default_threshold` of them come within the window.
- While the reporter does not see the FaultManager service (it is starting or
  restarting), or drops the PASSED because `max_pending` of its reports already
  wait and none of them is a repeat, the code is kept and its PASSED is sent at a
  later check. A FAILED reported meanwhile waits in the reporter and is sent when
  the FaultManager is back.
- A heal check never evicts a reporter: when the node's reporter was evicted
  (`max_tracked_nodes`), a new one is added at the least-recently-used end and
  the map stays over the cap until the next node that logs is added.
- The bridge tracks a listed code from its first occurrence until its PASSED is
  sent, so the state holds only listed codes seen within the last
  `heal_after_sec` (plus at most one check period), and codes waiting for the
  FaultManager service or for room in the reporter's queue.
- Whether PASSED heals the fault is the FaultManager's decision: it needs
  `healing_enabled: true`, `confirmation_threshold: -1` and
  `healing_threshold: 0`, as in the bringup preset. A repeating line can send
  several FAILED (an ERROR once per cooldown, a WARN on every occurrence past
  the threshold), and each moves the counter down to `confirmation_threshold`:
  with `-3` it sits at `-3` and one PASSED brings it only to `-2`, so the fault
  never heals. With the FaultManager defaults (`healing_enabled: false`,
  `confirmation_threshold: -1`) the status stays `CONFIRMED`, but one PASSED
  still changes the fault: its counter goes from `-1` to `0`, `last_passed` is
  set, and the FaultManager publishes an `UPDATED` event (sent on the gateway's
  SSE stream).
- The quiet time is measured on the node clock (`use_sim_time` is honoured),
  as the cooldown is. A wall timer checks every half window, at least once a
  second and at most ten times a second.

`0` (default) keeps the old behaviour: no PASSED is ever sent.

## Hard limitations (by construction)

- Only sees logs that reach `/rosout` via rclcpp from a still-alive node.
  Console-only loggers (e.g. some Micro XRCE-DDS / non-rclcpp loggers) are
  invisible.
- A node that crashes hard may not flush its final log to `/rosout`, so the
  terminating ERROR can be missed. Process-death detection belongs to a
  separate liveliness bridge, not here.
- The codes waiting to heal live in the bridge's memory only. If the bridge
  restarts, a fault whose line stopped before the restart gets no PASSED and
  stays `CONFIRMED` until it is cleared, or its line comes back and goes quiet
  again.

## Run it

```bash
# next to an existing stack + the medkit gateway/fault_manager
ros2 launch ros2_medkit_log_bridge log_bridge.launch.py
```

## Configuration (`config/log_bridge.yaml`)

| Param | Default | Meaning |
|-------|---------|---------|
| `rosout_topic` | `/rosout` | log topic to subscribe |
| `severity_floor` | `30` (WARN) | minimum level promoted; raise to `40` on chatty / constrained targets. Clamped to `[0, 50]` at load (a value out of range is corrected with a warning) |
| `code_prefix` | `LOG` | prefix for generated fault codes; normalized to `[A-Z0-9_]` at load |
| `readable_codes` | `true` | put the leading words of the message in the fault code (`LOG_<NODE>_<WORDS>_<HASH>`); `false` gives the `LOG_<NODE>_<HASH>` code of earlier releases for a message of ASCII characters (a namespaced node also needs `resolve_namespaced_nodes: false`) |
| `exclude_nodes` | `[]` | node-FQN substrings to skip |
| `include_only_nodes` | `[]` | if set, only promote nodes whose FQN matches |
| `max_tracked_nodes` | `512` | cap on per-node reporters; least-recently-used nodes evicted past this |
| `report_cooldown_sec` | `5.0` | per-fault_code forward debounce; `0.0` disables; finite, `0` to `1e9`, else `5.0` with a warning |
| `heal_after_sec` | `0.0` | report PASSED for a fault code once its line has not been logged for this long, so a log fault can heal; `0.0` (off) never sends PASSED; finite, `0` to `1e9`, else off with a warning; needs `heal_codes`; see [Healing](#healing-a-fault-whose-line-stopped-heal_after_sec-heal_codes) |
| `heal_codes` | `[]` | fault codes, or `*` patterns, that may heal; list only lines that repeat while their problem lasts; empty heals nothing |
| `resolve_namespaced_nodes` | `true` | find the logging node in the ROS graph so a namespaced node is reported as itself, not as its namespace; `false` keeps the first-segment rule; see [Namespaced nodes](#namespaced-nodes) |
| `exclude_medkit_stack` | `true` | skip medkit's own infrastructure nodes (`fault_manager`, gateway, the other bridges) so their logs do not feed back as faults; set `false` to debug medkit's own logs |

`exclude_nodes` / `include_only_nodes` match as **unanchored substrings**
against the node FQN: `planner` matches `/planner_server` and
`/robot1/planner_server`. Use a longer, more specific substring (e.g.
`/planner_server`) to avoid accidental matches.

`exclude_medkit_stack` likewise matches **unanchored substrings** (on the raw
logger name, so a namespaced `robot1.fault_manager` is still caught). A user
node whose name contains one of these tokens - e.g. `fault_manager` or
`diagnostic_bridge` - is therefore also skipped; set `exclude_medkit_stack:
false` (and use `exclude_nodes` for the real medkit nodes) if that collides
with your naming.
