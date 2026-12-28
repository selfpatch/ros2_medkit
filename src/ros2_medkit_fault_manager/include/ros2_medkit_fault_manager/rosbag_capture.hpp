// Copyright 2026 mfaferek93
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/writer.hpp>

#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_retention.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/retention_worker.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_log_sink.hpp"
#include "ros2_medkit_fault_manager/ros2/system_wall_clock.hpp"
#include "ros2_medkit_fault_manager/snapshot_capture.hpp"

namespace ros2_medkit_fault_manager {

/// A buffered message stored in the ring buffer
struct BufferedMessage {
  std::string topic;
  std::string message_type;
  std::shared_ptr<rclcpp::SerializedMessage> serialized_data;
  /// Wall-clock receipt time. Written to the bag.
  int64_t timestamp_ns{0};
  /// Steady-clock receipt time. Ages the message in the ring buffer.
  int64_t steady_ns{0};
};

/// Manages rosbag recording with ring buffer for time-window capture
///
/// This class implements a "black box" style recording where messages are
/// continuously buffered in memory. When a fault is confirmed, the buffer
/// is flushed to a bag file along with continued recording for a short
/// period after the fault.
///
/// Lifecycle:
/// - start() begins buffering messages (or lazy_start waits for PREFAILED)
/// - on_fault_confirmed() flushes buffer to bag file
/// - on_fault_cleared() and on_fault_healed() delete the fault's recordings when the retention says so
///
/// Only one recording is open at a time (one ring buffer, one writer, one post-roll
/// state machine). Right after a post-fault window closes the ring buffer holds nothing
/// of the capture's own making: the flush that opened it moved the whole deque out, and
/// everything published during the window went straight to that bag instead of the
/// buffer. A fault confirming in that moment - typically the second fault of a burst -
/// therefore has no pre-fault history to write, and gets a post-fault-only recording
/// instead of nothing (a bag holding just its own duration_after_sec window). With
/// duration_after_sec == 0 no window exists and such a fault gets no bag.
///
/// How often that state is reached depends on the topic mode: the broad ones also
/// capture /fault_manager/events, and reporting a fault publishes there, so the next
/// fault usually finds that one message. See design/index.rst.
class RosbagCapture {
 public:
  /// Probe a rosbag2 storage backend. Returns std::nullopt when the backend is
  /// usable, or the failure reason (never throws). Injectable so tests can force a
  /// backend unavailable without depending on which plugins CI happens to install.
  using StorageProbeFn = std::function<std::optional<std::string>(const std::string & format)>;

  /// Create rosbag capture with its own retention, limited by @p config, and an inline worker:
  /// every unlink runs on the thread whose call caused it.
  /// @param node ROS 2 node for creating subscriptions and timers
  /// @param storage Fault storage for persisting bag file metadata
  /// @param config Rosbag configuration
  /// @param snapshot_config Snapshot configuration (for topic resolution when topics="config")
  /// @param storage_probe Optional storage-backend probe override (default: real probe)
  /// @param wall_clock Optional wall clock for message stamps and recording times (default: system clock).
  ///        Must outlive the capture.
  RosbagCapture(rclcpp::Node * node, FaultStorage * storage, const RosbagConfig & config,
                const SnapshotConfig & snapshot_config, StorageProbeFn storage_probe = {},
                const core::WallClock * wall_clock = nullptr);

  /// Create rosbag capture on a retention and a worker the caller owns, as the fault manager
  /// node does. The caller drains @p retention_worker after stop() and before it destroys this
  /// capture: a floor pass posted to it runs on this capture. The policy snapshot of @p retention
  /// sets the floor (min_free_disk_mb), read at each check and pass.
  /// @param retention Retention decisions over @p storage
  /// @param retention_worker Removes the directories a clear frees, runs the floor passes
  RosbagCapture(rclcpp::Node * node, FaultStorage * storage, const RosbagConfig & config,
                const SnapshotConfig & snapshot_config, std::shared_ptr<core::RosbagRetention> retention,
                std::shared_ptr<RetentionWorker> retention_worker, StorageProbeFn storage_probe = {});

  ~RosbagCapture();

  // Non-copyable, non-movable
  RosbagCapture(const RosbagCapture &) = delete;
  RosbagCapture & operator=(const RosbagCapture &) = delete;
  RosbagCapture(RosbagCapture &&) = delete;
  RosbagCapture & operator=(RosbagCapture &&) = delete;

  /// Subscribe a topic for capture with a known message type. A type that failed
  /// for this topic before is not tried again (and not logged again) until the
  /// topic's type changes or start() runs again (in the fault manager node that is
  /// a restart of the node). Returns whether the topic is subscribed now. Used by the discovery path; exposed for unit
  /// testing.
  bool subscribe_with_type(const std::string & topic, const std::string & msg_type);

  /// Start the ring buffer recording
  /// If lazy_start is false, this is called automatically on construction
  void start();

  /// Stop recording and clean up subscriptions. Returns once every recording closed
  /// so far has its manifest and rows (see wait_for_stored_recordings()).
  void stop();

  /// Block until every recording closed so far has been through the store worker:
  /// its manifest written and its rows stored, or the bag discarded. A post-fault
  /// recording is closed on the executor thread and stored on the worker, so its
  /// rows appear shortly after the timer fires, not when it fires.
  void wait_for_stored_recordings();

  /// Check if ring buffer is currently running
  bool is_running() const;

  /// Called when a fault enters PREFAILED state (for lazy_start mode)
  /// @param fault_code The fault code that entered PREFAILED
  void on_fault_prefailed(const FaultId & id);

  /// Called when a fault is confirmed - flushes buffer to bag file. A fault that
  /// confirms while the previous fault's post-roll is still running is attached
  /// to that recording (same burst, same window) rather than losing its bag.
  /// @param fault_code The fault code that was confirmed
  void on_fault_confirmed(const FaultId & id);

  /// Called when a fault is cleared - core::RosbagRetention::on_fault_cleared() decides and deletes
  /// its rows; the directories no other fault names are removed on the retention worker. Only when
  /// it deleted, a fault cleared during its burst's post-roll is dropped from the in-flight
  /// recording state and never gets a row. Runs under the core mutex.
  /// @param fault_code The fault code that was cleared
  void on_fault_cleared(const FaultId & id);

  /// Called when a fault heals - as on_fault_cleared(), with
  /// core::RosbagRetention::on_fault_healed().
  /// @param fault_code The fault code that healed
  /// @return true when the heal deletes the fault's recordings, also when the removal failed
  bool on_fault_healed(const FaultId & id);

  /// One pass of the free-space floor (min_free_disk_mb). Runs only on the retention worker thread,
  /// so one pass runs at a time. While the measured free space is below the floor, it takes one
  /// core::RosbagRetention::evict_one_for_space() step, removes the directory and measures again. It
  /// reads the floor again at each step, so a runtime change applies to the next step. It never
  /// deletes a recording on another file system than the measured one, nor one whose directory this
  /// process cannot remove or look up. A recording whose directory does not exist loses its rows with
  /// no measurement. A removal that fails ends the pass, and so does a removal after which
  /// FreeSpace::free did not go up (one INFO line); the next pass carries on.
  /// @p new_recording_id is the recording just stored, created at @p new_created_at_ns: each step
  /// takes its priority as the limit, deletes it only when nothing else is left, its drop logged with
  /// the drop line, and leaves a recording created at or after it at that priority to its own pass.
  /// Empty for the periodic pass, which has no limit. Ends with one DEBUG line
  /// `floor pass: removed=<n> free=<bytes> floor=<bytes> met=<true|false> source=<filesystem|test-capacity>`,
  /// and with one WARN when it stops below the floor because nothing is left to delete. That WARN is logged once;
  /// it is logged again only after a pass met the floor. Does nothing when the floor is off. False when a step
  /// failed in the storage or the free space could not be read.
  bool run_floor_pass(const std::string & new_recording_id, int64_t new_created_at_ns);

  /// Topic of the raw fault reports in every recording: one std_msgs/msg/String per
  /// FAILED/PASSED report, JSON {fault_code, event, severity, description, source_id,
  /// stamp_ns}. The fault manager stores only state transitions, so this is the only
  /// place a debounce pattern (a loose connector's FAILED/PASSED/FAILED before a
  /// steady fault) survives, and it sits on the same timeline as the sensor data.
  static constexpr const char * kFaultEventsTopic = "/medkit/fault_events";

  /// Topic of the confirmation record in every recording: one std_msgs/msg/String per
  /// confirmation the recording serves (its own fault and each fault attached to it),
  /// JSON {fault_code, stamp_ns, fault: {...} | null, freeze_frame: {topic: value} |
  /// null, freeze_frame_captured_at_ns}. Read from the fault store at confirm time, so a
  /// bag copied off the robot carries the fault's state without the store. Written again
  /// when the snapshot capture finishes while the bag is open (see SnapshotRun).
  static constexpr const char * kFreezeFrameTopic = "/medkit/freeze_frame";

  /// Topic of the ROS graph snapshot in every recording: one std_msgs/msg/String
  /// beside each confirmation record (phase "confirm") and one when the post-fault
  /// window closes (phase "window_end"), JSON {fault_code, phase, stamp_ns, nodes:
  /// [{name, publishers, subscribers, services}] | null, topics: {name: [types]} | null}, null
  /// for a listing that could not be read, the three lists of a node included. Taken
  /// from the fault manager's own graph view, so a bag read offline shows which
  /// nodes were up, and which went away during the window.
  static constexpr const char * kTopologyTopic = "/medkit/topology";

  /// Topic of the capture's settings in every recording: one std_msgs/msg/String
  /// written when the bag opens, JSON {fault_code, stamp_ns, node, versions:
  /// {ros2_medkit_fault_manager, ros_distro, rmw}, rosbag: {the effective capture
  /// settings}, parameters: {name: value} of the fault manager node}. A bag read
  /// offline then says how it was recorded (window, topic scope, format) and by what.
  static constexpr const char * kConfigTopic = "/medkit/config";

  /// Every record topic. The names are reserved: a topic of another node with one of them is
  /// not captured.
  static constexpr std::array<const char *, 4> kRecordTopics = {kFaultEventsTopic, kFreezeFrameTopic, kTopologyTopic,
                                                                kConfigTopic};

  /// Most reports kept per fault code in the pre-fault window, so one flapping
  /// detector cannot push the other codes' reports out.
  static constexpr size_t kMaxReportsPerCode = 64;

  /// Upper bound on how many extra faults one recording is registered for.
  static constexpr size_t kMaxAttachedFaults = 32;

  /// Most fault codes held in the pre-fault report window. A report for a new code
  /// past it replaces the code whose last report is oldest, among the codes that hold only PASSED
  /// reports if there are any (one warning per process). When every code holds a FAILED report, a
  /// PASSED report of a new code is not held. Together with
  /// kMaxReportsPerCode, kMaxReportDescriptionBytes and kMaxReportSourceIdBytes it
  /// bounds the report rings, which live outside max_buffer_mb. A report serialises
  /// to under 1.7 KiB (1024 + 256 bytes of escaped text, a fault code of at most
  /// 256 plain bytes, the other fields), so about 128 x 64 x 1.7 KiB = 14 MiB at worst.
  static constexpr size_t kMaxReportCodes = 128;

  /// A report's description is cut so its JSON-escaped form fits in this many bytes.
  static constexpr size_t kMaxReportDescriptionBytes = 1024;

  /// A report's source_id is cut so its JSON-escaped form fits in this many bytes.
  static constexpr size_t kMaxReportSourceIdBytes = 256;

  /// Record one raw report. Called for every report the node receives, before the
  /// fault manager acts on it, so the report that confirms a fault is already held
  /// when the capture flushes. Kept apart from the topic ring buffer: that buffer
  /// drops its oldest messages under max_buffer_mb and is empty until a lazy
  /// capture starts, and neither may cost the reports. Inside a post-fault window
  /// the report is written straight to the open bag. No-op when disabled.
  void record_fault_report(const std::string & fault_code, bool failed, uint8_t severity,
                           const std::string & description, const std::string & source_id);

  /// While alive, a snapshot capture of @p fault_code is running. It runs beside the recording, so
  /// the confirmation record may lack its freeze frame. The end writes the record again, with the
  /// frame, for every fault of that code the recording serves, unless the bag has that frame. With
  /// wait_for_snapshot, a recording whose window ends first stays open for it, apart from the
  /// capture state: the next fault opens its own bag meanwhile. By code: one capture can serve several sources.
  class SnapshotRun {
   public:
    SnapshotRun(RosbagCapture & capture, const std::string & fault_code);
    ~SnapshotRun();
    SnapshotRun(const SnapshotRun &) = delete;
    SnapshotRun & operator=(const SnapshotRun &) = delete;
    SnapshotRun(SnapshotRun &&) = delete;
    SnapshotRun & operator=(SnapshotRun &&) = delete;

   private:
    RosbagCapture & capture_;
    uint64_t run_{0};
  };

  /// Most recordings that wait for a snapshot at once. Each holds an open writer; one more closes
  /// the oldest without its frame.
  static constexpr size_t kMaxWaitingRecordings = 8;

  /// Get current configuration
  const RosbagConfig & config() const {
    return config_;
  }

  /// Check if rosbag capture is enabled
  bool is_enabled() const {
    return config_.enabled;
  }

  /// Whether a topic is a high-bandwidth sensor stream (image/points/depth/compressed),
  /// auto-excluded from broad-mode capture. Static + public so it is directly testable.
  static bool is_high_bandwidth_topic(const std::string & topic);

  /// Suffix of the directory that reserves a bag path while its writer opens.
  static constexpr const char * kBagPathClaimSuffix = ".claim";

  /// Reserve a bag path under @p base_path that no recording owns. Starts at
  /// @p timestamp_ms and moves on by 1 ms while the name is taken or reserved, so the
  /// id format is unchanged. The reservation is released with release_bag_path_claim()
  /// once the writer has created the directory.
  /// @return The path, or std::nullopt when @p base_path is unusable or no name is free.
  /// Static + public so the collision handling is testable without a live recording.
  static std::optional<std::string> claim_bag_path(const std::string & base_path, const std::string & fault_code,
                                                   int64_t timestamp_ms);

  /// Drop the reservation claim_bag_path() made for @p bag_path.
  static void release_bag_path_claim(const std::string & bag_path);

  /// Build the single path component naming a fault's bag directory.
  ///
  /// `NAME_MAX` caps one path component at 255 bytes, and rosbag2 writes the
  /// data file inside the directory as `<component>_<n>.<ext>`, so the
  /// component has to leave that room too. A `fault_code` long enough to
  /// overrun the budget is kept only up to a bounded prefix, which is why this
  /// does not simply trust the validator's maximum: the two limits answer to
  /// different things, and a code the fault services accept must still yield a
  /// directory the filesystem will take.
  ///
  /// A truncated name carries a digest of the whole code, and has to: two
  /// distinct codes sharing a long prefix would otherwise name one directory,
  /// and nothing downstream would reject it. `rosbag_files.file_path` has no
  /// UNIQUE constraint, and two rows pointing at one bag is a supported state
  /// rather than an error - it is how a burst of correlated faults shares a
  /// recording. The collision would be written, not refused, and the losing
  /// writer's failure is swallowed by `flush_to_bag`.
  ///
  /// Shortening costs no lookup. A bag is found through the `rosbag_files`
  /// table, which stores the path it was created with, so nothing recomputes
  /// this name from a fault code.
  ///
  /// Static + public so the budget is testable without a live recording.
  /// @param fault_code Validated fault code (no `/`, so no traversal).
  /// @param timestamp_ms Milliseconds since the epoch, taken by the caller.
  static std::string bag_directory_name(const std::string & fault_code, int64_t timestamp_ms);

 private:
  /// Outcome of a ring-buffer flush. "Nothing was buffered" and "the bag could not
  /// be written" used to share one empty-string return, but they call for opposite
  /// reactions: an empty buffer at a post-fault window boundary is the expected
  /// state for a burst's later fault and still deserves a recording, while an I/O
  /// failure must never have a post-roll opened on top of it.
  enum class FlushStatus {
    kOk,           ///< Buffered messages were written; active_writer_ stays open.
    kEmptyBuffer,  ///< Nothing was buffered; no writer was opened, nothing to clean up.
    kIoError,      ///< Path creation, writer open or write failed; the partial bag is gone.
  };

  struct FlushResult {
    FlushStatus status{FlushStatus::kEmptyBuffer};
    std::string bag_path;  ///< Set only when status == kOk.
  };

  /// The constructor body both constructors share: storage backend resolution and the start.
  void init(StorageProbeFn storage_probe);

  /// Initialize subscriptions for configured topics
  void init_subscriptions();

  /// Message callback for all subscribed topics. @p latched: the subscription is
  /// transient-local, so the topic may stay silent long after this message.
  void message_callback(const std::string & topic, const std::string & msg_type,
                        const std::shared_ptr<const rclcpp::SerializedMessage> & msg, bool latched);

  /// Write one message to active_writer_, creating its topic first. Caller holds writer_mutex_.
  /// @return False when no writer is open or the message could not be copied.
  /// @throws what rosbag2 throws
  bool write_to_open_bag(const std::string & topic, const std::string & msg_type, int64_t timestamp_ns,
                         const rclcpp::SerializedMessage & msg);

  /// write_to_open_bag() for a message of the ring buffer. The recording starts no later than its
  /// receipt. Caller holds writer_mutex_.
  void write_buffered(const BufferedMessage & message);

  /// Write the retained @p sample to the open bag, stamped @p timestamp_ns. Takes writer_mutex_.
  /// Never throws.
  void write_latched(const BufferedMessage & sample, int64_t timestamp_ns);

  /// write_latched() for a bag opened with an empty ring buffer. Never throws.
  void write_latched_to_empty_bag();

  /// Keep @p sample in latched_samples_ and drop what the limits no longer allow. Caller holds
  /// buffer_mutex_.
  void retain_latched(const BufferedMessage & sample);

  /// The retained samples of the topics in @p scope (empty = all) that @p messages does not hold.
  /// Caller holds buffer_mutex_.
  std::vector<BufferedMessage> latched_missing_from(const std::deque<BufferedMessage> & messages,
                                                    const std::set<std::string> & scope) const;

  /// Move what arrived since the flush from the ring buffer to the open bag. Never throws.
  /// @p then_write_directly also sets recording_post_fault_ as the buffer is taken, so that every
  /// message goes either there or straight to the bag; the caller then holds post_fault_timer_mutex_.
  void write_arrived_messages(bool then_write_directly);

  /// While alive, the ring buffer and the held reports drop nothing for their age: a flush slower than duration_sec
  /// would otherwise lose what arrived as it started. The RAM cap still applies.
  class KeepArrivals {
   public:
    explicit KeepArrivals(RosbagCapture & capture);
    ~KeepArrivals();
    KeepArrivals(const KeepArrivals &) = delete;
    KeepArrivals & operator=(const KeepArrivals &) = delete;
    KeepArrivals(KeepArrivals &&) = delete;
    KeepArrivals & operator=(KeepArrivals &&) = delete;

   private:
    RosbagCapture & capture_;
  };

  /// Prune old messages from buffer based on duration_sec
  void prune_buffer();

  /// Resolve which topics to record based on config: graph name -> name to subscribe with
  std::map<std::string, std::string> resolve_topics() const;

  /// Resolve the publisher-offered QoS for a topic so capture is faithful
  /// (falls back to SensorDataQoS when no publisher is known or qos_match is off)
  rclcpp::QoS resolve_topic_qos(const std::string & topic) const;

  /// Compute the entity topic set for a fault (the faulting source node's
  /// pub/sub topics + /tf, intersected with the subscribed set). Empty set =
  /// scope unresolved. Never throws; failures degrade to an empty set.
  std::set<std::string> compute_entity_topics(const FaultId & id);

  /// In "entity" mode, compute the set of topics to write for a confirmed fault
  /// (the faulting source node's pub/sub topics + /tf). Empty set = write all.
  void resolve_entity_topics(const std::string & fault_code, std::set<std::string> topics);

  /// In "entity" mode, union an attached fault's entity topics into the active
  /// capture filter so its data reaches the shared bag from the attach onwards
  /// (empty resolution widens to all topics). Returns the retained samples of the topics it adds,
  /// stamped with the time of the attach, for the caller to write. Caller holds post_fault_timer_mutex_.
  std::vector<BufferedMessage> widen_capture_filter_for(const FaultId & id, const std::set<std::string> & topics);

  /// A copy of the active entity filter. Empty = write every topic.
  std::set<std::string> capture_filter() const;

  /// Whether a topic should be written to the bag given the active entity filter
  bool should_capture_topic(const std::string & topic) const;

  /// Get message type for a topic
  std::string get_topic_type(const std::string & topic) const;

  /// Flush ring buffer to a bag file
  /// @param fault_code The fault code to associate with the bag
  /// @return The flush outcome. On kOk the bag path is set and active_writer_ is
  ///         left open for the post-fault window; on kEmptyBuffer no writer was
  ///         opened; on kIoError the partial bag has already been removed.
  FlushResult flush_to_bag(const std::string & fault_code);

  /// Put @p messages back in front of what the buffer received meanwhile and apply the
  /// buffer limits again. Takes buffer_mutex_.
  void restore_buffer(std::deque<BufferedMessage> messages);

  /// The open-time quota check for a new recording of @p fault_code. Counts the buffered bytes
  /// on @p entity_topics, or the whole buffer when it is empty, as the flush writes them. Reads
  /// the buffer under buffer_mutex_ and releases it before the retention is asked.
  bool quota_admits_recording(const FaultId & id, const std::set<std::string> & entity_topics);

  /// The open-time floor check: false when the free space is already below the floor and no
  /// recording at the priority of @p fault_code can be deleted. A failed read lets it start.
  bool floor_admits_recording(const FaultId & id);

  /// One free-space measurement under the storage path.
  struct FreeSpace {
    uint64_t available{0};  ///< Bytes this process may write: the floor is met or not on this
    /// Rises with each byte a removal frees, also while available stays 0: the free blocks with the
    /// root reserve (f_bfree), or the test capacity less the used bytes, not floored at 0.
    int64_t free{0};
  };

  /// The free space on the filesystem of the storage path, measured on its nearest existing
  /// directory, so a path not created yet is measured where it will be created. With a test
  /// capacity file: the capacity it holds less the regular files under the storage path. A failed
  /// read: one WARN, nothing.
  std::optional<FreeSpace> measure_free_space() const;

  /// Fill missing_paths, other_device_paths and unremovable_paths of @p scope from the stored
  /// recording directories: missing when lstat fails with ENOENT or ENOTDIR; unremovable when it
  /// fails otherwise, or without write and search permission for this process on the directory or
  /// its parent; other device on another file system than the nearest existing directory of the
  /// storage path.
  /// @throws a storage failure
  void list_unreclaimable(core::SpaceScope & scope) const;

  /// After a stored recording created at @p created_at_ns: post a floor pass for it to the retention
  /// worker. Each step reads its priority.
  void post_floor_pass(const std::string & recording_id, int64_t created_at_ns);

  /// The floor in bytes from the policy snapshot the retention publishes now. 0 = off, also without
  /// valid rules.
  uint64_t floor_bytes() const;

  /// Open a fresh bag for @p fault_code: generate the path, create its parent
  /// directory and open active_writer_. Independent of the ring buffer, so a
  /// post-fault-only recording can use it with nothing buffered.
  /// @return The bag path, or std::nullopt when the open failed (never throws).
  std::optional<std::string> open_bag_writer(const std::string & fault_code);

  /// Drop active_writer_ and remove the partial bag at @p bag_path.
  void discard_active_writer(const std::string & bag_path);

  /// Reserve a free bag path for a fault, see claim_bag_path()
  std::optional<std::string> generate_bag_path(const std::string & fault_code) const;

  /// Calculate total size of a bag directory
  size_t calculate_bag_size(const std::string & bag_path) const;

  /// Write manifest.json into a closed recording. Logs and carries on when it cannot.
  void write_manifest(const std::string & bag_path, int64_t created_at_ns);

  /// A post-fault recording whose writer is closed, on its way to the store worker.
  struct ClosedRecording {
    std::string bag_path;
    /// Empty when the primary fault was cleared during the post-roll.
    FaultId fault_id;
    std::set<FaultId> attached_ids;
    /// Per code of the recording, the delete generation it read at its latest confirmation.
    core::DeleteGenerations delete_generations;
    double duration_sec{0.0};
    int64_t created_at_ns{0};
  };

  /// Hand @p recording to the store worker, starting it the first time.
  void enqueue_closed_recording(ClosedRecording recording);

  /// A recording that ended, with its writer still open.
  struct EndedRecording {
    std::unique_ptr<rosbag2_cpp::Writer> writer;
    ClosedRecording recording;
    /// As recorded_frames_, for this recording.
    std::map<FaultId, int64_t> frames;
    /// Keys of snapshot_runs_ it waits for.
    std::set<uint64_t> snapshots;
  };

  /// Keep @p ended open if wait_for_snapshot is set and a snapshot of one of its faults is running. Returns the
  /// recording to close now: @p ended itself, the oldest waiting one past kMaxWaitingRecordings, or none. The caller
  /// holds post_fault_timer_mutex_ and closes it after releasing that.
  std::optional<EndedRecording> hold_for_snapshots_locked(EndedRecording ended);

  /// Keys of the running snapshots of the codes in @p frames, none without wait_for_snapshot. The caller holds
  /// post_fault_timer_mutex_.
  std::set<uint64_t> snapshots_running_for_locked(const std::map<FaultId, int64_t> & frames) const;

  /// Write @p record to a recording that waits. The caller holds post_fault_timer_mutex_. Never throws.
  void write_to_ended(EndedRecording & ended, const BufferedMessage & record);

  /// Close the writer and queue the recording for the store. The caller holds no lock of this class.
  void close_ended_recording(EndedRecording ended);

  /// Close every waiting recording without its frame (stop()).
  void close_waiting_recordings();

  /// Write the frames of snapshot @p run and close the recordings that waited for it only.
  void finish_snapshot(uint64_t run);

  /// The store worker: runs store_closed_recording() for each queued recording,
  /// until the destructor asks it to stop and the queue is empty.
  void store_worker_loop();

  /// Write the manifest, measure the bag and store its rows, or discard the bag.
  /// Hashing reads every storage file, so this never runs on the executor thread.
  /// Never throws.
  void store_closed_recording(const ClosedRecording & recording);

  /// Make @p rows durable for the finished bag at @p bag_path, or discard the bag.
  ///
  /// Both finalisation paths end here, so a bag that cannot be looked up never
  /// survives on disk: retrieval is keyed by fault code and the quota enumerates
  /// rows, so a directory with no row is unreachable, uncounted, and can never be
  /// evicted to make room. Except a store in doubt: it returns no paths, the new
  /// directory stays, and a cap victim's directory can stay when the commit was applied.
  ///
  /// The decisions are core::RosbagRetention::store(). The bag is discarded here when
  /// every fault of it is cleared or the store failed, and nothing else. A failed quota
  /// keeps it: by then the rows are committed, and removing the directory would strand
  /// them - unreadable for good, and still charged against max_total_storage_mb. The
  /// directories the store freed are removed here, before the caller logs the stored
  /// bag, and each removal is logged once it is done.
  ///
  /// Never throws. One caller runs on the store worker, where an escaping exception
  /// would terminate; the other runs on the capture pool, which would swallow it
  /// into a log with the bag already orphaned.
  ///
  /// A recording the quota refused (core::StoreResult::kDroppedOverQuota) is removed here too,
  /// and logged once the directory is gone. A store in doubt (core::StoreResult::kInDoubt) keeps
  /// the bag and logs one warning: its rows may be committed.
  ///
  /// @p joined holds, per code of the rows, the delete generation it read at its latest
  /// confirmation into the recording: a row whose code had a delete action since is not stored.
  ///
  /// @return True when the rows are known to be durable.
  bool store_rows_or_discard_bag(std::vector<RosbagFileInfo> rows, const std::string & bag_path,
                                 const core::DeleteGenerations & joined);

  /// Start the post-fault window: re-arm the timer, creating it the first time.
  ///
  /// The timer is created once and re-armed, never replaced per recording. A timer
  /// per recording had the confirming capture-pool worker creating one - a node
  /// mutation, which is why the call sits under node_ops_mutex_ - while the executor
  /// thread destroyed the previous one, and the two coincide exactly in the
  /// burst-at-the-boundary case this class exists to serve. The destruction side is
  /// not ours to serialise: `AnyExecutable::timer` is a strong reference, so the
  /// executor holds the last one and runs the destructor after the callback returns,
  /// outside any mutex we could take. Re-arming removes the second party instead of
  /// trying to lock it, and costs one allocation for the life of the capture.
  ///
  /// The window is always config_.duration_after_sec, so the period is fixed when
  /// the timer is built and reset() restarts that same period. It is not a parameter
  /// here: rclcpp offers no way to re-arm at a different one, and taking it would
  /// promise a per-recording window the body cannot deliver. duration_after_sec is
  /// read once at construction and never changes for the life of the node.
  ///
  /// Caller must hold post_fault_timer_mutex_.
  void arm_post_fault_timer();

  /// Timer callback for post-fault recording
  void post_fault_timer_callback();

  /// Close the in-flight post-fault recording, hand it to the store worker (for the
  /// triggering fault and every fault attached to it) and clear the recording
  /// state. Idempotent - a no-op when no post-roll is running, so the post-fault
  /// timer and stop() can both call it.
  void finalize_post_fault_recording();

  /// Whether @p fault_code is the fault the running recording was opened for.
  /// Cheap, and checked before the entity scope is resolved: a level-triggered
  /// reporter re-confirming the same fault would otherwise pay for a fault-store read
  /// and a full graph enumeration on every repeat, none of which it can use.
  bool is_current_recording_primary(const FaultId & id) const;

  /// Attach @p fault_code to the in-flight post-fault recording, if there is one.
  /// @p generation is the delete generation @p fault_code read at this confirmation. A code
  /// already in the recording, primary or attached, takes it too.
  /// @return nullopt when no recording is running and the caller may open a bag. Otherwise the
  /// fault is handled (attached, already recording, or over the attachment cap) and the caller
  /// must write the returned retained samples, possibly none, to the open bag.
  std::optional<std::vector<BufferedMessage>>
  attach_to_active_recording(const FaultId & id, const std::set<std::string> & entity_topics, uint64_t generation);

  /// Drop @p fault_code from the in-flight recording state, so the finalize writes no row for it.
  /// Takes post_fault_timer_mutex_ and releases it before it returns.
  void detach_from_active_recording(const FaultId & id);

  /// Try to subscribe to a single topic
  /// @param topic The topic to subscribe to
  /// @return True if subscription was created, false if type couldn't be determined
  bool try_subscribe_topic(const std::string & topic);

  /// Timer callback for retrying topic discovery
  void discovery_retry_callback();

  /// Default storage probe: opens a throwaway bag for @p format. Returns
  /// std::nullopt when usable, or the failure reason (never throws), so the caller
  /// can degrade gracefully instead of terminating the node.
  std::optional<std::string> default_storage_probe(const std::string & format) const;

  /// Serialises the calls that MUTATE THE NODE - creating a timer or a
  /// subscription, and destroying the ones we own. rclcpp node internals are not
  /// thread-safe for concurrent entity creation or destruction (the rcutils_hash_map
  /// class of race, issue 375), and this class touches them from three threads: the
  /// capture-pool worker that confirms a fault, the executor thread that runs the
  /// discovery and post-fault timers, and whichever thread calls start()/stop().
  /// Same remedy as SnapshotCapture::node_ops_mutex_.
  ///
  /// Innermost in the lock order, and never held across bag I/O.
  std::mutex node_ops_mutex_;

  /// Storage-backend probe (the default real probe, or a test override).
  StorageProbeFn storage_probe_;

  rclcpp::Node * node_;
  FaultStorage * storage_;
  /// Wall clock read when no other is given.
  ros2::SystemWallClock system_wall_clock_;
  /// Wall clock for message stamps, bag names and recording times.
  const core::WallClock * wall_clock_;
  RosbagConfig config_;
  SnapshotConfig snapshot_config_;

  /// Log sink of the retention and the worker this capture builds itself; null otherwise.
  std::unique_ptr<ros2::RosLogSink> own_log_sink_;
  std::shared_ptr<core::RosbagRetention> retention_;
  std::shared_ptr<RetentionWorker> retention_worker_;
  /// The pass ran out of candidates below the floor and logged it. Cleared when a pass meets the floor.
  /// Read and written by floor passes only, which run on the retention worker.
  bool exhausted_logged_{false};
  /// ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE when this capture was built; empty = measure the filesystem.
  std::string capacity_file_;

  /// Ring buffer for messages
  mutable std::mutex buffer_mutex_;
  std::deque<BufferedMessage> message_buffer_;
  /// Running byte size of message_buffer_ (guarded by buffer_mutex_), for the RAM cap
  size_t buffer_bytes_{0};
  /// Set by KeepArrivals (guarded by buffer_mutex_)
  bool keep_arrivals_{false};
  /// Latest samples of the transient-local topics (guarded by buffer_mutex_), oldest first. The
  /// ring drops a message after duration_sec, and /tf_static or a map is published once: without
  /// these a later bag would not have it. Many nodes can publish parts of /tf_static, so more than
  /// the newest sample is kept while they are small. The payload is shared with the ring.
  std::deque<BufferedMessage> latched_samples_;
  /// Payload bytes of latched_samples_ (guarded by buffer_mutex_), counted against the RAM cap.
  size_t latched_bytes_{0};
  static constexpr size_t kMaxLatchedSamplesPerTopic = 100;
  static constexpr size_t kMaxLatchedBytesPerTopic = 1024UL * 1024UL;

  /// Raw fault reports of the last duration_sec, per fault code, at most
  /// kMaxReportsPerCode each (see record_fault_report). reports_mutex_ is a leaf
  /// lock like buffer_mutex_: never held across another lock.
  mutable std::mutex reports_mutex_;
  struct ReportRing {
    std::deque<BufferedMessage> reports;
    /// Steady-clock receipt time of the newest FAILED report, also after it left @c reports.
    int64_t last_failed_steady_ns{0};

    /// Whether @c reports, never empty here, still holds a FAILED report.
    bool holds_failed() const {
      return last_failed_steady_ns >= reports.front().steady_ns;
    }
  };
  std::map<std::string, ReportRing> report_rings_;
  /// Set once a code's reports were dropped because of kMaxReportCodes (one warning).
  std::atomic<bool> report_codes_capped_{false};
  /// Set once a configured topic was left out for its reserved name (one warning).
  mutable std::atomic<bool> reserved_topic_warned_{false};

  /// Hold @p report in its code's ring. Takes reports_mutex_.
  /// @return False when a post-fault window is open: the report belongs in its bag.
  bool hold_report(const std::string & fault_code, bool failed, const BufferedMessage & report);

  /// Drop the held reports received more than duration_sec ago. Caller holds reports_mutex_.
  void drop_aged_reports_locked();

  /// Move every held report out, oldest first across all codes. Takes reports_mutex_.
  std::deque<BufferedMessage> take_reports();

  struct FreezeFrameRecord {
    BufferedMessage message;
    /// When the frame in @c message was captured, 0 when it holds none.
    int64_t captured_at_ns{0};
  };

  /// Build the kFreezeFrameTopic message for @p id from the fault store,
  /// stamped now. Reads the store, so call it before taking any lock. A store
  /// failure leaves the failing part null rather than dropping the message.
  FreezeFrameRecord make_freeze_frame_record(const FaultId & id) const;

  /// Whether the running post-fault recording already serves @p id, as its
  /// own fault or an attached one. Takes post_fault_timer_mutex_.
  bool is_in_current_recording(const FaultId & id) const;

  /// Write one /medkit/ record to the open bag. Takes writer_mutex_. A failed write is logged.
  /// @return False when no writer is open (the window closed since the caller's check).
  bool write_record(const BufferedMessage & record);

  /// write_record() for a caller that already holds writer_mutex_.
  bool write_record_locked(const BufferedMessage & record);

  /// Build the kTopologyTopic message for @p fault_code, stamped now. Enumerates
  /// the ROS graph, so call it before taking any lock. A node that leaves while it
  /// is read is listed with what could be read of it, and a listing that failed is null.
  BufferedMessage make_topology_message(const std::string & fault_code, const char * phase) const;

  /// Build the kConfigTopic message for the recording of @p fault_code, stamped now.
  /// Reads the node's parameters, so call it before taking any lock.
  BufferedMessage make_config_message(const std::string & fault_code) const;

  /// Topics to write for the in-flight capture in "entity" mode (guarded below).
  /// Empty = no entity filter, write everything buffered (manual modes / fallback).
  mutable std::mutex capture_topics_mutex_;
  std::set<std::string> active_capture_topics_;

  /// Subscriptions (kept alive for continuous recording)
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;

  /// Running state
  std::atomic<bool> running_{false};

  /// Post-fault recording state
  FaultId current_fault_id_;
  std::string current_bag_path_;
  /// Faults confirmed while the post-roll was already running. They share the
  /// recording window (one root cause, one burst), so each gets a metadata row
  /// pointing at the same bag when it finalises.
  std::set<FaultId> attached_fault_ids_;
  /// Every fault whose confirmation record is in the recording, with the capture time of the
  /// freeze frame in it (0 = none), so a repeat adds nothing. Includes the faults past
  /// kMaxAttachedFaults, which get no row. Same lock and lifetime as attached_fault_ids_.
  std::map<FaultId, int64_t> recorded_frames_;
  /// Per code of the in-flight recording, primary and attached, the delete generation it read at
  /// its latest confirmation. Guarded by post_fault_timer_mutex_.
  core::DeleteGenerations recording_generations_;
  /// Snapshot captures in progress (see SnapshotRun): key to fault code. Guarded by
  /// post_fault_timer_mutex_, as is waiting_recordings_, oldest first.
  std::map<uint64_t, std::string> snapshot_runs_;
  uint64_t last_snapshot_run_{0};
  std::deque<EndedRecording> waiting_recordings_;
  /// Protects post_fault_timer_, the recording_post_fault_ transitions and the
  /// state above against concurrent access from on_fault_confirmed() (capture-pool
  /// thread) and post_fault_timer_callback() / stop() (executor thread). The
  /// node-level rosbag mutex serialises confirmations against each other but NOT
  /// against the timer, so this lock is the only thing ordering the two.
  ///
  /// Lock order (no cycle; every edge below is one-directional):
  ///   node rosbag mutex -> post_fault_timer_mutex_ -> capture_topics_mutex_
  ///   node rosbag mutex -> post_fault_timer_mutex_ -> writer_mutex_
  ///   node rosbag mutex -> post_fault_timer_mutex_ -> pending_mutex_
  ///   node rosbag mutex -> post_fault_timer_mutex_ -> node_ops_mutex_
  ///   node rosbag mutex -> retention mutex -> storage lock (the delete generation, the open-time quota and
  ///   floor checks)
  ///   core mutex -> retention mutex -> storage lock (the clear and heal hooks decide and remove)
  ///   core mutex -> post_fault_timer_mutex_ (then the hooks detach a code the retention deleted)
  ///   core mutex -> retention worker queue lock (the hooks post the removals)
  ///   node rosbag mutex -> retention worker queue lock (a store on the capture pool posts its floor pass)
  ///   retention mutex -> storage lock, with no lock of this class held (a floor pass on the retention worker)
  ///   plugin_mutex() (file-scope, in rosbag_capture.cpp) -> writer_mutex_
  /// The hooks hold neither the retention mutex nor post_fault_timer_mutex_ while they take the
  /// other, and no path takes the core mutex or a lock of this class under the retention mutex.
  /// No other lock is taken under buffer_mutex_ or reports_mutex_; write_arrived_messages() takes the
  /// one, then the other, under writer_mutex_.
  /// The paths that take
  /// capture_topics_mutex_ or writer_mutex_ on their own (the flush loop, the
  /// post-roll write path) release each before taking the next, so they add no
  /// reverse edge. plugin_mutex() is taken either alone, to close a writer already
  /// moved out of active_writer_, or as the OUTER of the pair in open_bag_writer();
  /// no path takes it while holding any lock of this class, and the finalise paths
  /// close their writer only after post_fault_timer_mutex_, capture_topics_mutex_
  /// and writer_mutex_ are all released. Everything that hands the RECORDING over -
  /// the guard, the start time, the writer - must happen inside one
  /// post_fault_timer_mutex_ critical section, or a confirmation racing a finalise
  /// ends up owning half of the previous recording's state.
  mutable std::mutex post_fault_timer_mutex_;
  rclcpp::TimerBase::SharedPtr post_fault_timer_;
  std::atomic<bool> recording_post_fault_{false};

  /// When the open recording started, on the MONOTONIC clock: the moment the writer
  /// opened for a post-fault-only bag, or that moment less the age of the oldest
  /// flushed message for a full one. Read when the recording is finalised so
  /// duration_sec reports the span the bag covers instead of the configured window -
  /// a short buffer or a post-fault-only bag would otherwise claim history it does
  /// not hold. Monotonic and not the wall clock that timestamps messages, because a
  /// wall clock that steps backwards mid-window turns an elapsed time negative and
  /// the duration is then reported as zero. Atomic and exchanged inside the
  /// post_fault_timer_mutex_ critical section that clears the recording guard, so a
  /// confirmation racing the finalise cannot have its own start time attributed to
  /// the bag being closed.
  std::atomic<int64_t> recording_started_at_ns_{0};

  /// Payload bytes written to the open writer, reset when a writer opens. The open-time quota check
  /// counts them for a recording that is closed but not stored yet.
  std::atomic<size_t> recording_bytes_{0};

  /// Closed recordings the store worker has not finished, by directory, with their payload bytes.
  /// A leaf lock: nothing else is taken under it.
  std::mutex pending_mutex_;
  std::map<std::string, size_t> pending_bytes_;

  /// Active writer for current bag (kept open during post-fault recording)
  std::unique_ptr<rosbag2_cpp::Writer> active_writer_;
  /// Guards DATA ACCESS to active_writer_ and created_topics_, and nothing else.
  /// Held only for a pointer handover or for one create_topic()/write() call, so
  /// the two paths that take it in the hot path - message_callback() during a
  /// post-roll and the flush loop - never wait behind bag I/O.
  ///
  /// It deliberately does NOT cover a Writer's construction, its open() or its
  /// destruction. Those reach rosbag2's storage-plugin loader, whose racing state
  /// is process-global rather than per capture, so an instance member cannot
  /// exclude the thread that matters. They are serialised by plugin_mutex() in
  /// rosbag_capture.cpp instead; see its definition for the crash, the reason it is
  /// leaked, and the measurements.
  ///
  /// Order with respect to that lock: plugin_mutex() -> writer_mutex_. Only
  /// open_bag_writer() holds both, and it takes them in that order. Every
  /// destruction site for a writer that was active_writer_ therefore has one
  /// shape - move the writer out of active_writer_ under writer_mutex_, RELEASE
  /// writer_mutex_, then destroy it under plugin_mutex() - because closing in
  /// place under writer_mutex_ would add the reverse edge and deadlock against a
  /// concurrent open. default_storage_probe()'s writer is a separate case: it is
  /// local, never becomes active_writer_, and so is constructed, opened and
  /// destroyed under plugin_mutex() alone, without writer_mutex_ ever entering
  /// the picture.
  std::mutex writer_mutex_;
  std::set<std::string> created_topics_;

  /// Topic types cache
  mutable std::mutex topic_types_mutex_;
  std::map<std::string, std::string> topic_types_;

  /// Discovery retry state
  rclcpp::TimerBase::SharedPtr discovery_retry_timer_;
  std::vector<std::string> pending_topics_;
  int discovery_retry_count_{0};

  /// resolve_topics() as of init_subscriptions(), the only writer.
  std::map<std::string, std::string> subscribe_names_;

  /// Topics already subscribed (guards against duplicate subscriptions when the
  /// broad-mode discovery timer re-resolves the topic set).
  std::set<std::string> subscribed_topics_;

  /// Topic -> the type whose subscription failed (its package cannot be loaded
  /// here). Not retried while the topic keeps that type; cleared on start().
  std::map<std::string, std::string> unloadable_types_;

  /// Store worker. Owned by the capture and joined in the destructor. The queue is
  /// FIFO, so the quota sweeps run in the order the recordings closed. It takes no
  /// other lock of this class, so it adds nothing to the lock order above. The
  /// retention's mutex is taken with no lock of this class held.
  std::mutex store_mutex_;
  std::condition_variable store_cv_;
  std::deque<ClosedRecording> store_queue_;
  bool store_busy_{false};
  bool store_stopping_{false};
  std::thread store_thread_;

  /// True in broad modes ("all"/"auto"/"entity"): the discovery timer keeps
  /// re-resolving for the capture's lifetime so topics whose publishers appear
  /// after startup are still subscribed (dynamic capture). False in fixed modes
  /// (config/explicit/list), where only the initial set is retried.
  bool dynamic_discovery_{false};
};

}  // namespace ros2_medkit_fault_manager
