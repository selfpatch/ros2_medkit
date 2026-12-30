^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_fault_manager
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* **Breaking:** Fault events are now published on two topics: ``~/events`` keeps ``RELIABLE`` + ``VOLATILE`` QoS (depth 100) for live listeners, and ``~/events_history`` publishes the same ``FaultEvent`` messages with ``RELIABLE`` + ``TRANSIENT_LOCAL`` QoS (depth 100) for gateway SSE restart recovery without leaking transient-local history to volatile readers in the same process. Broad rosbag discovery skips ``~/events_history`` to avoid duplicate recordings, and ``RosbagCapture`` keeps ``FaultEvent`` subscriptions volatile. **Upgrade:** the fault manager and the gateway must come from the same release (`#1015 <https://github.com/selfpatch/ros2_medkit/pull/1015>`_)

0.8.0 (2026-12-22)
------------------
* Per-source fault records. A code set to ``per_source: true`` in ``fault_thresholds.config_file`` gets one record for each source that reports it, owned by the ``source_id`` of that source. Each record has its own debounce counter, status, severity, snapshots, freeze frame, rosbag recordings, retention and near-miss series, and is cleared on its own. A code without the flag keeps one record that all its sources share (owner ``*``). A CRITICAL fault skips debounce. For a ``per_source`` record this check reads its stored severity, the highest ever reported for the record. For a shared record it reads the severity of the report. Retention caps (``max_per_fault``, ``max_bags_per_fault``, near misses) count per record. At start the fault manager warns when an active record (any status other than CLEARED) does not match the mode of its code. A bad ``per_source`` value names the key and drops the file, and ``per_source`` in an entity thresholds file is ignored with a warning (`#1004 <https://github.com/selfpatch/ros2_medkit/pull/1004>`_, `#1006 <https://github.com/selfpatch/ros2_medkit/pull/1006>`_)
* When several records of one code confirm while the capture of that code waits or runs, they share that capture: it is sampled once and written under each owner. Audit rows carry the owner of the record. The owner is empty for a shared record, so existing chains still verify. An older audit log gets the new column when it is opened. The ``Fault cleared`` log line says ``owner=``. The rosbag ring buffer ages messages on the steady clock, so a step of the wall clock no longer empties it (`#1006 <https://github.com/selfpatch/ros2_medkit/pull/1006>`_)
* ``~/list_rosbags`` lists a recording when a reporting source of one of its records equals ``entity_fqn`` or lies below it on path segments: ``/robot/arm`` matches ``/robot/arm/joint`` and does not match ``/robot/arm2``. Before, the source had to be equal (`#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* Rosbag retention rules. ``snapshots.rosbag.retention.*`` sets, per fault, a ``priority`` (0-1000), ``over_quota`` (``keep`` or ``drop``), ``max_bags``, ``keep_first``, ``on_healed`` and ``on_cleared`` (``keep`` or ``delete``) and ``max_age_sec`` (keys ``active``, ``healed``, ``cleared``). A field comes from the first level that sets it: the fault code, the first matching pattern of ``pattern_order``, the severity, then ``defaults``. A new recording evicts only recordings of equal or lower priority, lowest first. A recording that still does not fit follows ``over_quota``. Without any retention parameter the quota evicts the oldest recordings first, as before. Most errors keep the node running without the rules, make the quota a hard stop for new recordings and report the fault ``ROSBAG_RETENTION_CONFIG_INVALID``. A key with more segments than the grammar allows, or an empty ``pattern_order`` list, stops the fault manager with exit code 1. See ``config/rosbag_retention.example.yaml`` (`#834 <https://github.com/selfpatch/ros2_medkit/pull/834>`_, `#835 <https://github.com/selfpatch/ros2_medkit/pull/835>`_, `#841 <https://github.com/selfpatch/ros2_medkit/pull/841>`_, `#844 <https://github.com/selfpatch/ros2_medkit/pull/844>`_, `#858 <https://github.com/selfpatch/ros2_medkit/pull/858>`_, `#859 <https://github.com/selfpatch/ros2_medkit/pull/859>`_, `#860 <https://github.com/selfpatch/ros2_medkit/pull/860>`_)
* A clear answers before the recording directories it frees are deleted. A worker thread deletes them and logs ``Recording removed: <id> (fault cleared)`` after each one. At shutdown the node waits for the queued removals (`#835 <https://github.com/selfpatch/ros2_medkit/pull/835>`_)
* ``snapshots.rosbag.retention.min_free_disk_mb`` (default 0, off) keeps that much free space on the filesystem of ``storage_path``: below it, whole recordings are deleted in eviction order. ``sweep_interval_sec`` (default 60, 1 to 86400) sets the period of the job that runs the age and free-space passes. The job runs only when a ``max_age_sec`` key or ``min_free_disk_mb`` is above 0 (`#860 <https://github.com/selfpatch/ros2_medkit/pull/860>`_, `#861 <https://github.com/selfpatch/ros2_medkit/pull/861>`_)
* A capture waits in the queue with its fault's priority: a free worker runs the highest first, and a full queue drops the lowest first. ``capture_queue_full_policy`` decides only among equal priorities (`#863 <https://github.com/selfpatch/ros2_medkit/pull/863>`_)
* A retention parameter given at startup can be changed while the node runs, for example with a ``PUT`` on the fault manager's configurations in the gateway. A change that adds an error is refused with 400 and changes nothing. Adding or removing a rule needs a restart, and a change is lost at restart (`#864 <https://github.com/selfpatch/ros2_medkit/pull/864>`_)
* The fault manager checks the recorded rosbag directories at startup. A set ``storage_path`` holds an empty marker file ``.ros2_medkit_rosbag_store.<id>`` and the fault database saves the same id (new table ``rosbag_store``). When the marker is not found (a disk that is not mounted, another disk at the path), nothing is removed, one ERROR names the path and the fault ``ROSBAG_STORAGE_UNAVAILABLE`` (CRITICAL) is reported. Mount the disk, or create the marker the ERROR names, to clear it. Before, the first ``GetRosbag`` or ``ListRosbags`` removed the rows of every missing directory. **Upgrade:** a 0.7.x database whose rosbag rows name no directory that still exists under a set ``storage_path`` starts with ``ROSBAG_STORAGE_UNAVAILABLE``. Create the marker the ERROR names to take the path as it is (`#862 <https://github.com/selfpatch/ros2_medkit/pull/862>`_)
* A recording is kept when PostgreSQL loses the connection while its metadata commits and the outcome is unknown. Before, its directory was deleted even when the row was committed (`#856 <https://github.com/selfpatch/ros2_medkit/pull/856>`_)
* New service ``~/delete_rosbag`` (``DeleteRosbag``) deletes one recording once every linked fault is CLEARED or HEALED. It answers ``not_found``, ``fault_active`` (with ``active_fault_codes``) or ``storage_unavailable``. With the audit log on, a delete appends one ``rosbag_deleted`` event per linked fault, also with ``audit_log.transitions: confirmed_only``. ``~/list_rosbags`` takes ``all_recordings`` and returns each recording's ``priorities`` and ``deletable``, and ``unavailable_recording_ids``, the recordings it could not look up. **Upgrade:** the fault manager and the gateway must come from the same release, because ``ListRosbags.srv`` changed (`#857 <https://github.com/selfpatch/ros2_medkit/pull/857>`_, `#862 <https://github.com/selfpatch/ros2_medkit/pull/862>`_, `#865 <https://github.com/selfpatch/ros2_medkit/pull/865>`_)
* A storage error fails only the request: a SQLite database locked longer than the 5 s busy timeout, a failed read or a statement PostgreSQL rejects no longer ends the process. A service answers with its failure shape (``success=false`` and the message, ``accepted=false`` for ``ReportFault``, an empty list for ``ListFaults``) and logs an ERROR. A SQLite read error is no longer read as "no rows". Every write is one transaction, so a refused write changes nothing. A confirmation or report the storage committed gets its event, audit record and capture from a later read, with the commit time. A PostgreSQL commit of unknown outcome answers ``accepted=false`` or ``success=false`` and is announced only when the storage says it committed (`#924 <https://github.com/selfpatch/ros2_medkit/pull/924>`_)
* A snapshot captures a latched topic (a map, a mode, ``/tf_static``) from the sample its publisher retains. Capture subscribes with the QoS the publishers offer: reliable when all are reliable, transient-local when all are. A background subscription stays best-effort and volatile, except on a latched topic. A capture of a latched topic takes 100 to 300 ms longer (`#929 <https://github.com/selfpatch/ros2_medkit/pull/929>`_)
* A topic given with a relative name (``joint_states``, ``~/state``) or remapped on the fault manager node is found on the graph by snapshot and rosbag capture (`#926 <https://github.com/selfpatch/ros2_medkit/pull/926>`_)
* A rosbag topic whose message type cannot be loaded is logged once and is tried again when its type changes. Before, it was logged twice a second (`#920 <https://github.com/selfpatch/ros2_medkit/pull/920>`_)
* The fault manager exits with code 0 when it is stopped while it starts. A real startup failure still exits with 1 (`#899 <https://github.com/selfpatch/ros2_medkit/pull/899>`_)
* Builds with GCC 8 and glibc 2.28 (Humble on RHEL 8) (`#893 <https://github.com/selfpatch/ros2_medkit/pull/893>`_)
* **Breaking (C++ API):** ``FaultStorage`` and ``CaptureHooks`` address a fault record by ``FaultId`` (``fault_code`` and ``owner``). ``report_fault_event``, ``get_fault``, ``clear_fault``, ``contains``, ``get_snapshots``, ``get_freeze_frame``, ``get_near_misses``, ``get_rosbag_file`` and ``get_rosbag_files`` take a ``FaultId``. ``check_time_based_confirmation`` and ``reclassify_healed_as_cleared`` return ``FaultId`` values. ``list_faults`` is no longer virtual: a storage implements the new pure ``list_fault_entries``. ``get_ids_by_code`` is new and pure. The rosbag virtuals ``store_rosbag_file``, ``store_rosbag_files``, ``delete_rosbag_file``, ``delete_rosbag_files``, ``delete_rosbag_recording`` and ``set_max_rosbags_per_fault`` are removed. ``apply_rosbag_changes``, ``get_rosbag_store_id`` and ``set_rosbag_store_id`` are new and pure. ``CaptureHooks::capture_now`` takes a ``FaultId`` and the fault's severity, and ``on_prefailed`` and ``on_cleared`` take a ``FaultId``. ``FaultRecord`` gets the new field ``confirmed_at_ns``. It is the last field and has a default value. **Upgrade:** port a storage written for 0.7.x to these signatures (`#834 <https://github.com/selfpatch/ros2_medkit/pull/834>`_, `#835 <https://github.com/selfpatch/ros2_medkit/pull/835>`_, `#862 <https://github.com/selfpatch/ros2_medkit/pull/862>`_, `#924 <https://github.com/selfpatch/ros2_medkit/pull/924>`_, `#863 <https://github.com/selfpatch/ros2_medkit/pull/863>`_, `#992 <https://github.com/selfpatch/ros2_medkit/pull/992>`_, `#1004 <https://github.com/selfpatch/ros2_medkit/pull/1004>`_)
* **Breaking:** at start the fault manager reads each parameters file it is given a second time and stops with exit code 1 when the ROS YAML loader read a parameter name differently from the file. The loader reads the keys that follow an empty mapping (``{}``), or a dotted key that holds a mapping inside another mapping, one level too deep: after ``fault_codes.GNSS_LOST: {priority: 900}`` the key ``defaults`` becomes ``fault_codes.defaults``. In 0.7.x those keys were applied under the moved name without a message. Every section that applies to the node is checked, ``/**`` included, also keys meant for other nodes. The message names the file, the parameter and the line of the key that caused it. **Upgrade:** remove the empty mapping or write its keys out, and write a nested dotted key as nested keys (`#841 <https://github.com/selfpatch/ros2_medkit/pull/841>`_)
* **Breaking:** The fault database is migrated once, on the first connection, in one transaction. SQLite and PostgreSQL get an ``owner`` column on faults, snapshots, freeze frames, recording links and near misses, and every existing row becomes the shared record of its code, with its ``reporting_sources``. The migration is one way: an earlier release cannot use the migrated database. **Upgrade:** to be able to go back, take a backup before the first start: stop the fault manager and copy ``faults.db`` together with ``faults.db-wal`` and ``faults.db-shm`` (the store runs in WAL mode), or take a ``pg_dump``. With ``audit_log.enabled: true``, 0.8.0 also adds an ``owner`` column to ``fault_audit.db``. 0.7.2 still opens the file and appends to it. Its ``FaultAuditLog::verify()`` fails at the first row that 0.8.0 wrote for a ``per_source`` record. To keep an audit log that 0.7.2 verifies, also copy ``fault_audit.db`` with its ``-wal`` and ``-shm`` files (or the file ``audit_log.database_path`` names) (`#992 <https://github.com/selfpatch/ros2_medkit/pull/992>`_, `#1006 <https://github.com/selfpatch/ros2_medkit/pull/1006>`_)
* **Breaking:** ``ReportFault`` refuses the ``source_id`` ``*``. ``ClearFault``, ``GetFault``, ``GetSnapshots`` and ``GetRosbag`` take an optional ``source_id`` that names one record. Without it they use the one record of the code that is not CLEARED. With several active records, a code configured shared means its shared record, and any other code is refused with a message that starts with ``ambiguous:`` and lists the owners. With no active record, a shared code means its shared record, and a code with one record means that one. ``GetRosbag`` also answers ``fault_owners``. **Upgrade:** pass ``source_id`` for a ``per_source`` code (`#1004 <https://github.com/selfpatch/ros2_medkit/pull/1004>`_, `#1006 <https://github.com/selfpatch/ros2_medkit/pull/1006>`_)
* **Breaking:** Correlation works on records. Rules still match by fault code. A root cause mutes and, with ``auto_clear_with_root``, clears the matching symptom records of every owner, and a cluster lists each member record. ``min_count``, the ``count`` of a cluster and ``muted_count`` count records, and ``include_muted`` lists one entry per muted record. Shared codes change too. A root cause that heals ends its relations like a clear: with ``auto_clear_with_root`` its symptoms are cleared and the end event lists them in ``auto_cleared_codes``, and without it they are unmuted and keep their status. A clear with ``skip_correlation_auto_clear`` unmutes its symptoms. A symptom cleared by the cascade unmutes its own symptoms. Before, the symptoms stayed hidden in these cases. A FAILED report that leaves a record HEALED is not correlated. **Upgrade:** expect the symptoms of a healed root cause to show again (`#1005 <https://github.com/selfpatch/ros2_medkit/pull/1005>`_)
* Build only: a Release build has no null-dereference warning in ``rosbag_capture.cpp`` (`#978 <https://github.com/selfpatch/ros2_medkit/pull/978>`_)
* Test only: the rosbag entity-scope test waits until the scope resolves (`#989 <https://github.com/selfpatch/ros2_medkit/pull/989>`_)
* Contributors: @bburda, @ahmedsleem109, @aravindsairam, @taylanisleyici

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* Recordings: every bag gets a unique path and the recording just stored is kept, a recording is hashed and stored off the executor thread, and a clear that arrives while a row is being stored takes that row (`#785 <https://github.com/selfpatch/ros2_medkit/pull/785>`_)
* A recording's reported size is the sum of the storage files its metadata names, and a bag's metadata is followed only to a storage file inside the bag. The snapshots payload no longer advertises a route that was removed (`#679 <https://github.com/selfpatch/ros2_medkit/pull/679>`_)
* ``report_fault`` holds a burst of requests from one reporter instead of dropping part of it (`#789 <https://github.com/selfpatch/ros2_medkit/pull/789>`_)
* A fault code can be debounced by the code, not only by who reported it (`#690 <https://github.com/selfpatch/ros2_medkit/pull/690>`_)
* A background snapshot topic that does not exist at startup is subscribed once it appears (`#775 <https://github.com/selfpatch/ros2_medkit/pull/775>`_)
* Fault clusters: the cluster severity stays current on re-reports, an active cluster's representative is reassigned without a pending cluster (`#772 <https://github.com/selfpatch/ros2_medkit/pull/772>`_), and the positive debounce counter is reset when a critical fault confirms immediately (`#773 <https://github.com/selfpatch/ros2_medkit/pull/773>`_)
* A time-based confirmation is as visible as a reported one, and muting is honoured on the timer path. ``healing_threshold`` is 0 (it was 3) in ``config/fault_manager.yaml`` and in the gateway's ``config/bringup_params.yaml``. ``bringup_params.yaml`` turns healing on, so with it one PASSED report now heals a fault: a fault from the action status bridge heals when its action recovers, where 0.7.0 kept it CONFIRMED. ``fault_manager.yaml`` keeps healing off, so there the new value counts once healing is turned on (`#643 <https://github.com/selfpatch/ros2_medkit/pull/643>`_)
* Optional PostgreSQL storage backend, off by default (``-DPOSTGRES_SUPPORT=ON``). It reconnects after a database outage (`#651 <https://github.com/selfpatch/ros2_medkit/pull/651>`_)
* **Breaking (C++ API):** the ``FaultStorage`` virtuals in ``fault_storage.hpp`` changed: ``report_fault_event`` takes ``ReportKind`` and ``int64_t`` nanoseconds, and ``check_time_based_confirmation`` takes ``int64_t``. A storage written for 0.7.0 no longer overrides them. Storage, thresholds, correlation, the audit log and the report, clear, list and get handling live in a ROS-free core (`#740 <https://github.com/selfpatch/ros2_medkit/pull/740>`_, `#741 <https://github.com/selfpatch/ros2_medkit/pull/741>`_, `#742 <https://github.com/selfpatch/ros2_medkit/pull/742>`_, `#743 <https://github.com/selfpatch/ros2_medkit/pull/743>`_, `#744 <https://github.com/selfpatch/ros2_medkit/pull/744>`_)
* Parameters have upper bounds, for example 64 for ``snapshots.capture_pool_size`` (`#742 <https://github.com/selfpatch/ros2_medkit/pull/742>`_, `#744 <https://github.com/selfpatch/ros2_medkit/pull/744>`_)
* Contributors: @bburda, @mfaferek93, @ahmedsleem109, @gstavrinos, @onur-ulusoy, @Akinzou

0.7.0 (2026-08-27)
------------------
* Rosbag black-box recordings are no longer limited to one per fault code. A fault that re-confirms keeps a bounded history of recordings instead of overwriting the previous one, controlled by the new ``snapshots.rosbag.max_bags_per_fault`` (default ``1``, which reproduces the previous behaviour exactly; ``0`` = unlimited). Retention is keep-newest and the bag is unlinked only when no fault still references it, so a burst that shares one recording behaves as before. Internally the ``rosbag_files`` grain changed from "one row per fault" to "one row per (fault, recording) link": ``recording_id`` is now a stored, indexed column, and the legacy column-level ``UNIQUE(fault_code)`` is replaced by a ``UNIQUE INDEX`` on ``(fault_code, file_path)`` through an automatic, idempotent table rebuild on first open. Four latent defects are fixed on the way: quota eviction deleted by fault code rather than by recording, ``get_rosbag_file`` had no ``ORDER BY`` and would have served an arbitrary recording, the stale-row self-heals deleted a fault's entire history because one bag had vanished from disk, and both ``delete_rosbag_file`` / ``delete_rosbag_files`` read only the first ``file_path`` of a fault, so deleting a fault with several recordings removed every row but left all but one bag on disk - unreachable and still charged against the quota (`#623 <https://github.com/selfpatch/ros2_medkit/pull/623>`_, `#620 <https://github.com/selfpatch/ros2_medkit/issues/620>`_)
* Optional append-only, hash-chained audit log of fault state transitions: each transition appends one immutable row (``record_hash = sha256(prev_hash + canonical(event))`` via OpenSSL EVP SHA-256) with a persisted chain head, a ``verify`` routine, a read API, and retention that seals a segment anchor before pruning. Time-based (PREFAILED->CONFIRMED) auto-confirmations are also audited. ``verify`` reads the chain head directly from the database, so deleting the newest row together with the head row is reported as tampering instead of silently recovering. ``BEFORE UPDATE`` / ``BEFORE DELETE`` triggers reject out-of-band edits as defense-in-depth. The chain is unkeyed and stored in a single writable file, so ``verify`` detects edits/deletions that did not recompute the chain (casual or accidental tampering); it is not a defence against an attacker who can rewrite the whole file. Off by default (`#487 <https://github.com/selfpatch/ros2_medkit/pull/487>`_, `#483 <https://github.com/selfpatch/ros2_medkit/issues/483>`_)
* **Breaking:** the default rosbag storage format is ``mcap`` again. ``snapshots.rosbag.format`` now defaults to ``"mcap"``, so black-box recordings land as ``.mcap`` files instead of ``.db3``, and the filename a bulk-data download serves changes with them. The storage plugins are declared explicitly and the plugin loader is serialised, which is what makes the format selectable reliably rather than dependent on load order. Set ``snapshots.rosbag.format: sqlite3`` to keep the previous on-disk format (`#610 <https://github.com/selfpatch/ros2_medkit/pull/610>`_)
* Freeze-frame: a compact JSON snapshot of the entity's data is persisted when a fault is confirmed, so the state at the moment of confirmation survives the fault being cleared (`#491 <https://github.com/selfpatch/ros2_medkit/pull/491>`_)
* A fault that confirms inside an active post-roll window keeps its black-box recording instead of finding the buffer already finalised (`#561 <https://github.com/selfpatch/ros2_medkit/pull/561>`_), and a fault landing on a recording-window boundary gets its own bag rather than none (`#594 <https://github.com/selfpatch/ros2_medkit/pull/594>`_)
* The debounce counter is clamped and the confirmed / healed status is latched, so a counter cannot run past its threshold and a status cannot silently regress (`#484 <https://github.com/selfpatch/ros2_medkit/pull/484>`_)
* A PASSED event no longer re-dates a fault - ``first_occurred`` keeps marking the start of the current occurrence - and genuine SSE loss is counted rather than absorbed (`#573 <https://github.com/selfpatch/ros2_medkit/pull/573>`_)
* The near-miss series survives a fault being cleared, so acknowledging a fault no longer discards the evidence gathered around it (`#629 <https://github.com/selfpatch/ros2_medkit/pull/629>`_)
* The fault manager's YAML parameter file supports launch substitutions, so a path can be composed at launch time instead of being fixed in the file (`#634 <https://github.com/selfpatch/ros2_medkit/pull/634>`_)
* Build and test only: the package is instrumented for coverage (`#582 <https://github.com/selfpatch/ros2_medkit/pull/582>`_), every launch test lives under ``test/integration`` and takes a DDS domain at run time (`#628 <https://github.com/selfpatch/ros2_medkit/pull/628>`_, `#551 <https://github.com/selfpatch/ros2_medkit/pull/551>`_, `#597 <https://github.com/selfpatch/ros2_medkit/pull/597>`_)
* A ``fault_code`` up to the advertised 256 characters is accepted, where the manager previously stopped at 128, and a long code no longer costs the recording: the rosbag filename is truncated with a digest instead of exceeding the filesystem's component limit (`#591 <https://github.com/selfpatch/ros2_medkit/pull/591>`_)
* Contributors: @bburda, @mfaferek93, @nnarain

0.6.0 (2026-06-22)
------------------
* Bounded concurrent snapshot capture under fault storms with a ``CaptureThreadPool`` and configurable capture pool / queue / overflow-policy parameters. The rosbag leg is serialized and the cooldown map is bounded, so a burst of simultaneous faults can no longer exhaust capture threads or grow memory without limit (`#456 <https://github.com/selfpatch/ros2_medkit/pull/456>`_)
* Entity-scoped rosbag capture by default (`#431 <https://github.com/selfpatch/ros2_medkit/pull/431>`_)
* Made rosbag capture enablement crash-safe (`#430 <https://github.com/selfpatch/ros2_medkit/pull/430>`_)
* The default rosbag storage format moved back from ``mcap`` to ``sqlite3``, which ships with rosbag2 and needs no extra package; ``mcap`` stayed selectable through ``snapshots.rosbag.format``. This came in with the crash-safety fix above and was not recorded at the time (`#430 <https://github.com/selfpatch/ros2_medkit/pull/430>`_)
* Contributors: @bburda, @mfaferek93

0.5.0 (2026-06-08)
------------------
* ``ClearFault`` honors the new ``skip_correlation_auto_clear`` request flag so per-entity fault clears can opt out of cascade-clearing correlated symptom fault codes (`#395 <https://github.com/selfpatch/ros2_medkit/issues/395>`_)
* Three-layer protection against unbounded snapshot growth (bounded buffers plus pruning)
* Concurrency and lifetime hardening: serialize concurrent subscription creation in ``SnapshotCapture``, join capture threads in the ``FaultManagerNode`` destructor, and defense-in-depth shutdown guards to prevent teardown crashes across distros
* Aggregation security hardening and improved test coverage
* Build: adopt the centralized ``ROS2MedkitWarnings`` and ``ROS2MedkitSanitizers`` cmake modules and ``bugprone`` / ``special-member-functions`` clang-tidy checks
* Contributors: @bburda

0.4.0 (2026-03-20)
------------------
* Per-entity confirmation and healing thresholds via manifest configuration (`#269 <https://github.com/selfpatch/ros2_medkit/pull/269>`_)
* Default rosbag storage format changed from ``sqlite3`` to ``mcap``
* Support for namespaced fault manager nodes - gateway resolves service/topic names when the fault manager runs in a custom namespace
* Build: use shared cmake modules from ``ros2_medkit_cmake`` package
* Build: centralized clang-tidy configuration
* Contributors: @bburda

0.3.0 (2026-02-27)
------------------
* Accurate HIGHEST_SEVERITY reassignment and stale ``fault_to_cluster_`` cleanup (`#221 <https://github.com/selfpatch/ros2_medkit/pull/221>`_)
* Clean up ``pending_clusters_`` when fault cleared before ``min_count`` (`#211 <https://github.com/selfpatch/ros2_medkit/pull/211>`_)
* Multi-distro CI support for ROS 2 Humble, Jazzy, and Rolling (`#219 <https://github.com/selfpatch/ros2_medkit/pull/219>`_, `#242 <https://github.com/selfpatch/ros2_medkit/pull/242>`_)
* Contributors: @bburda, @eclipse0922

0.2.0 (2026-02-07)
------------------
* Initial rosdistro release
* Central fault management node with ROS 2 services:

  * ReportFault - report FAILED/PASSED events with debounce filtering
  * GetFaults - query faults with filtering by severity, status, correlation
  * ClearFault - clear/acknowledge faults

* Debounce filtering with configurable thresholds:

  * FAILED events decrement counter, PASSED events increment
  * Configurable confirmation_threshold (default: -1, immediate)
  * Optional healing support (healing_enabled, healing_threshold)
  * Time-based auto-confirmation (auto_confirm_after_sec)
  * CRITICAL severity bypasses debounce

* Dual storage backends:

  * SQLite persistent storage with WAL mode (default)
  * In-memory storage for testing/lightweight deployments

* Snapshot capture on fault confirmation:

  * Topic data captured as JSON with configurable topic resolution
  * Priority: fault_specific > patterns > default_topics
  * Stored in SQLite with indexed fault_code lookup
  * Auto-cleanup on fault clear

* Rosbag capture with ring buffer:

  * Configurable duration, post-fault recording, topic selection
  * Lazy start mode (start on PREFAILED) or immediate
  * Auto-cleanup of bag files, storage limits (max_bag_size_mb)
  * GetRosbag service for bag file metadata

* Fault correlation engine:

  * Hierarchical mode: root cause to symptom relationships
  * Auto-cluster mode: group similar faults within time window
  * YAML-based configuration with pattern wildcards
  * Muted faults tracking, auto-clear on root cause resolution

* FaultEvent publishing on ~/events topic for SSE streaming
* Wall clock timestamps (compatible with use_sim_time)
* Contributors: Bartosz Burda, Michal Faferek
