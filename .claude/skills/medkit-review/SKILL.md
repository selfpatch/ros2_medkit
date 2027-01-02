---
name: medkit-review
description: Use when reviewing a ros2_medkit pull request, branch or diff, including your own before you open a pull request.
---

# Reviewing ros2_medkit

ros2_medkit is a program on a robot that happens to speak HTTP. Review it as robot software first
and as a web API last.

## 1. Read

Read the description, the linked issue, the earlier review threads and the whole diff. Then open the
changed files at the head of the pull request, and read the callers of every function that changed.

## 2. Robot pass

Do this pass before you look at the REST layer. Answer these questions for every changed function,
startup and shutdown included:

| Question | What to know |
|---|---|
| Which thread runs it, and what waits meanwhile? | The fault manager has one executor thread. The gateway has 2 executor threads and 6 HTTP workers, and a stream, a download or a wait holds one worker. Captures, recordings, retention and gateway subscriptions have their own worker threads, so look at the state they share. |
| How long does it take with the largest input? | Recordings of hundreds of megabytes, a map message, a graph with hundreds of nodes, a slow SD card, a node that does not answer. The gateway gives the fault manager 5 seconds. |
| What does it hold? | A mutex that a timer, a callback or the clear path also takes. |
| What does it keep, and what removes it? | Every map, queue, table and file. Look also at helper tables, at strings inside an entry, and at entries that only a clear removes. |
| What does it do when nothing changes? | Log lines, polling, database writes and graph rebuilds that repeat. |
| What does it cost at idle? | Each new node, service, thread and subscription takes memory in every process that has it. A new field in `ros2_medkit_msgs` takes less, but it breaks every client that was not rebuilt, and nothing reports an error. |
| What is left after a power cut, a restart or a clock jump? | Half-written files, rows without a file, durations measured on the wall clock. |

## 3. Code pass

Required CI jobs check formatting, ROS includes in the core, naked subscriptions in the gateway and
the fault manager, raw query parameters, undocumented error codes and fixed sleeps in tests. Spend
your time on what they do not check:

- The clang-tidy job passed. It does not block a merge.
- Subscriptions in plugins, in bridges and in the files that `check_no_naked_subscriptions.sh` leaves
  out are created and destroyed on one thread or under one lock.
- The new test fails without the fix. Read the assertion and ask which broken version would still
  pass it.
- Memory, SQLite and PostgreSQL storage behave the same.
- The change works on Humble, Jazzy and Lyrical, and with both Fast DDS and Cyclone DDS when it
  touches QoS or discovery.
- Plugins built for the last release still load, or `PLUGIN_API_VERSION` went up.
- The docs, the default config and the comments say what the code does now.

## 4. Keep or drop

Keep a finding when all three are true:

1. You can name the state or input, and what then goes wrong on the robot or for a client of the API.
   For a test, name the broken version that still passes it. For docs and comments, name the sentence
   that is now false.
2. The diff causes it or makes it worse.
3. You followed it through the code. When it depends on code outside the diff, open that code. If you
   cannot open it, keep the finding as a concrete question: what to check, and what breaks if the
   answer is bad.

Order the findings by harm to the robot: lost faults or data first, then blocked callbacks and
workers, then growth of memory and disk, then wrong answers of the API, then tests and docs.

These suggestions look right for a web service and are wrong here:

| Suggestion | Here |
|---|---|
| A bigger pool, or one that scales with the cores | The default is small so that the footprint is the same on every robot. Shorten the time a worker is held. Ask for more workers only when the pool no longer covers `sse.max_clients + data_provider.cold_wait_cap`. |
| An external cache, a broker, one database for many robots | A database belongs to one fault manager, and the robot has to work offline. |
| A new endpoint, service or topic for status or metrics | Leave it out, or use a response that already exists, such as `/health`. |
| Stricter HTTP conformance | Report it when a browser, curl or a generated client gets a wrong result, or when it opens a security hole. Name the client or the attack. |
| Windows support, null checks for objects that the node always passes, compatibility shims for code in this repository | There is no Windows build, and every caller can be changed in the same pull request. |
| A `@verifies` tag on an internal test | The tags are only for SOVD interoperability requirements. |

## 5. Write

The review is a list of comments, each with its `path:line`, and nothing else. Write one for every
finding that passed step 4, however many there are. If nothing passed, say that you found nothing.

Each comment has one problem in about 60 words: what happens and when, then the change you ask for.
Use plain sentences, and hyphens instead of em dashes. This is a good one, about a bug that is fixed
now:

> `audit_anchors` gets one row for every pruned segment, and nothing deletes them, but `verify()` reads
> only the newest one. So `audit_log` stays at its limit while `audit_anchors` grows with every fault
> transition, until the disk of a robot that runs for months is full and every append fails. Could you
> delete the older anchors when you write a new one?

Show the comments to the person who asked for the review. Post them only when that person says so.
