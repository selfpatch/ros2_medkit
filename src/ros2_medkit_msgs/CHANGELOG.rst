^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2_medkit_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.0 (2026-12-21)
------------------
* **Breaking:** ``ListRosbags.srv`` is extended. The request gains ``bool all_recordings``: true returns every stored recording and ignores ``entity_fqn``. The response gains ``int64[] priorities``, ``bool[] deletable`` and ``string[] unavailable_recording_ids``; ``priorities`` and ``deletable`` are parallel to ``fault_codes``. Rebuild every package that uses the service against the new messages, and the fault manager and the gateway with them (`#857 <https://github.com/selfpatch/ros2_medkit/pull/857>`_, `#862 <https://github.com/selfpatch/ros2_medkit/pull/862>`_, `#865 <https://github.com/selfpatch/ros2_medkit/pull/865>`_)
* New service ``DeleteRosbag.srv``: the request holds ``recording_id`` and ``scope_fault_codes``, the response ``success``, ``error_code`` (``not_found``, ``fault_active``, ``storage_unavailable``), ``error_message`` and ``active_fault_codes``. Packages that generate code for every service in ``ros2_medkit_msgs`` need a rebuild (`#865 <https://github.com/selfpatch/ros2_medkit/pull/865>`_)
* ``FaultEvent.msg``: the fields are unchanged. The comment of ``timestamp`` now says that it is the time of the change that the event reports. When the event is published late, after a storage read failed, it is the commit time (`#924 <https://github.com/selfpatch/ros2_medkit/pull/924>`_)
* **Breaking:** fault records. ``Fault.msg`` gains ``string owner``: the reporting source of a ``per_source`` record, ``*`` for a shared one, and ``FaultEvent`` carries it in its ``fault``. The requests of ``ClearFault``, ``GetFault``, ``GetSnapshots`` and ``GetRosbag`` gain ``string source_id``, and the response of ``GetRosbag`` gains ``string[] fault_owners``, in the order of ``fault_codes``. ``MutedFaultInfo.msg`` gains ``source_id`` and ``root_cause_source_id``, and ``ClusterInfo.msg`` gains ``fault_owners`` and ``representative_owner``. Ten interfaces change their type hash: ``Fault``, ``FaultEvent``, ``ListFaults``, ``ListFaultsForEntity``, ``MutedFaultInfo``, ``ClusterInfo``, ``ClearFault``, ``GetFault``, ``GetSnapshots`` and ``GetRosbag``. ``ReportFault`` keeps its hash, so a reporter that was not rebuilt keeps working, and it refuses the ``source_id`` ``*``. Any other peer that was not rebuilt gets no error. On Jazzy with Fast DDS it gets no fault events, and its ``ListFaults``, ``GetFault`` and ``ClearFault`` calls never answer. With Cyclone DDS ``ListFaults`` returns wrong entries. **Upgrade:** rebuild every node and client that uses these messages (`#1004 <https://github.com/selfpatch/ros2_medkit/pull/1004>`_, `#1005 <https://github.com/selfpatch/ros2_medkit/pull/1005>`_, `#1006 <https://github.com/selfpatch/ros2_medkit/pull/1006>`_)
* ``ListRosbags.srv``: the comments say that ``entity_fqn`` also matches the sources below it on path segments, and that an empty ``entity_fqn`` is refused unless ``all_recordings`` is true (`#1006 <https://github.com/selfpatch/ros2_medkit/pull/1006>`_, `#1007 <https://github.com/selfpatch/ros2_medkit/pull/1007>`_)
* Contributors: @ahmedsleem109, @bburda

0.7.2 (2026-11-19)
------------------
* No changes. Version aligned with the rest of the stack

0.7.1 (2026-11-18)
------------------
* ``Snapshot``, ``GetRosbag`` and ``ListRosbags`` define a recording's size as the sum of the storage files its metadata names. For a split recording that is more than the first file the download serves. The fields are unchanged (`#679 <https://github.com/selfpatch/ros2_medkit/pull/679>`_)
* Contributors: @bburda

0.7.0 (2026-08-27)
------------------
* ``GetRosbag.srv`` gains a ``recording_id`` request field (tried before ``fault_code`` and falling back to it when it names no recording, so a caller holding one identifier that may be either can set both; ``fault_code`` keeps its meaning of "the newest recording of this fault") and ``recording_id`` / ``fault_codes[]`` response fields. ``ListRosbags.srv`` gains a parallel ``recording_ids[]``. ``Snapshot.msg``'s ``bulk_data_id`` now carries a recording id for rosbag snapshots rather than the fault code; the field type is unchanged. Additive, but the service type hashes change, so the gateway and the fault manager must be deployed together (`#623 <https://github.com/selfpatch/ros2_medkit/pull/623>`_, `#620 <https://github.com/selfpatch/ros2_medkit/issues/620>`_)
* ``last_passed`` is exposed on the fault wire, so a consumer can tell when the monitored condition was last observed healthy without inferring it from the status (`#573 <https://github.com/selfpatch/ros2_medkit/pull/573>`_)
* Rosbag recordings are addressed by recording id rather than by fault code, so a fault holding several recordings can expose each one (`#623 <https://github.com/selfpatch/ros2_medkit/pull/623>`_)
* The fault contract documentation now matches the implementation on three points that had drifted: ``occurrence_count`` is an edge counter that advances on a new fault and on every re-raise after CLEARED, ``first_occurred`` marks the start of the current occurrence rather than the first one ever, and healed clears and SSE loss accounting are described as the code implements them (`#618 <https://github.com/selfpatch/ros2_medkit/pull/618>`_)
* Contributors: @bburda, @mfaferek93

0.6.0 (2026-06-22)
------------------
* No functional changes; version bump for the coordinated 0.6.0 release.
* Contributors: @bburda

0.5.0 (2026-06-08)
------------------
* New service definitions ``ListEntities.srv``, ``GetEntityData.srv``, ``GetCapabilities.srv`` and the ``EntityInfo.msg`` type for exposing the entity tree over ROS 2 services (`#330 <https://github.com/selfpatch/ros2_medkit/issues/330>`_)
* ``ClearFault.srv`` request gains a ``bool skip_correlation_auto_clear`` field so callers can opt out of cascade-clearing correlated symptom fault codes; out-of-tree callers must rebuild against the new message (`#395 <https://github.com/selfpatch/ros2_medkit/issues/395>`_)
* Contributors: @bburda, @mfaferek93

0.4.0 (2026-03-20)
------------------
* ``MedkitDiscoveryHint`` message type for beacon discovery publishers
* Contributors: @bburda

0.3.0 (2026-02-27)
------------------
* Multi-distro CI support for ROS 2 Humble, Jazzy, and Rolling (`#219 <https://github.com/selfpatch/ros2_medkit/pull/219>`_, `#242 <https://github.com/selfpatch/ros2_medkit/pull/242>`_)
* Contributors: @bburda

0.2.0 (2026-02-07)
------------------
* Initial rosdistro release
* Fault management messages:

  * Fault.msg - Core fault data model with severity levels (INFO/WARN/ERROR/CRITICAL)
    and debounce-based status lifecycle (PREFAILED/PREPASSED/CONFIRMED/HEALED/CLEARED)
  * FaultEvent.msg - Real-time event notifications (EVENT_CONFIRMED/EVENT_CLEARED/EVENT_UPDATED)
    with auto-cleared correlation codes
  * MutedFaultInfo.msg - Fault correlation muting metadata
  * ClusterInfo.msg - Fault clustering information

* Fault management services:

  * ReportFault.srv - Report fault events with FAILED/PASSED event model
  * GetFaults.srv - Query faults with filtering by severity, status, and correlation data
  * ClearFault.srv - Clear/acknowledge faults by fault_code
  * GetSnapshots.srv - Retrieve topic snapshots captured at fault time
  * GetRosbag.srv - Retrieve rosbag recordings associated with faults

* Contributors: Bartosz Burda, Michal Faferek
