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

#include "ros2_medkit_fault_manager/rosbag_capture.hpp"

#include <rcutils/types/uint8_array.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <rclcpp/serialization.hpp>
#include <rmw/rmw.h>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <set>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_manager/core/recording_manifest.hpp"
#include "ros2_medkit_fault_manager/time_utils.hpp"
#include "ros2_medkit_fault_manager/topic_name.hpp"

namespace ros2_medkit_fault_manager {

namespace {

/// Length of the valid UTF-8 sequence (RFC 3629) that starts at `s[i]`, or 0 when
/// the bytes there are not one.
size_t utf8_sequence_length(const std::string & s, size_t i) {
  const auto at = [&s](size_t k) {
    return static_cast<unsigned char>(s[k]);
  };
  const unsigned char lead = at(i);
  size_t n = 0;
  unsigned char lo = 0x80;
  unsigned char hi = 0xBF;
  if (lead >= 0xC2 && lead <= 0xDF) {
    n = 2;
  } else if (lead >= 0xE0 && lead <= 0xEF) {
    n = 3;
    lo = lead == 0xE0 ? 0xA0 : 0x80;
    hi = lead == 0xED ? 0x9F : 0xBF;
  } else if (lead >= 0xF0 && lead <= 0xF4) {
    n = 4;
    lo = lead == 0xF0 ? 0x90 : 0x80;
    hi = lead == 0xF4 ? 0x8F : 0xBF;
  } else {
    return 0;
  }
  if (i + n > s.size() || at(i + 1) < lo || at(i + 1) > hi) {
    return 0;
  }
  for (size_t k = i + 2; k < i + n; ++k) {
    if (at(k) < 0x80 || at(k) > 0xBF) {
      return 0;
    }
  }
  return n;
}

/// The longest prefix of `s` whose JSON string body, as nlohmann's dump() with
/// error_handler_t::replace writes it, fits in `max_bytes`. A control byte becomes
/// `\u00XX` (6 bytes) and an invalid UTF-8 byte U+FFFD (3 bytes), so a raw byte cap
/// alone does not bound the serialised report. A valid UTF-8 character is never split.
std::string cut_to_json_bytes(const std::string & s, size_t max_bytes) {
  size_t used = 0;
  size_t i = 0;
  while (i < s.size()) {
    const auto c = static_cast<unsigned char>(s[i]);
    size_t in = 1;
    size_t out = 1;
    if (c == '"' || c == '\\' || c == '\b' || c == '\f' || c == '\n' || c == '\r' || c == '\t') {
      out = 2;
    } else if (c < 0x20) {
      out = 6;
    } else if (c >= 0x80) {
      in = utf8_sequence_length(s, i);
      out = in;
      if (in == 0) {
        in = 1;
        out = 3;
      }
    }
    if (used + out > max_bytes) {
      break;
    }
    used += out;
    i += in;
  }
  return s.substr(0, i);
}

/// Installable package name for the storage plugin backing `format`, empty for
/// any other format.
///
/// The name an operator has to type, not the ROS package name: those differ by
/// the distro prefix and by underscore-versus-hyphen, so a message carrying the
/// ROS name leaves the reader to guess the translation.
std::string storage_plugin_package(const std::string & format) {
  const char * distro = std::getenv("ROS_DISTRO");
  const std::string d = (distro && *distro) ? distro : "$ROS_DISTRO";
  if (format == "mcap") {
    return "ros-" + d + "-rosbag2-storage-mcap";
  }
  if (format == "sqlite3") {
    return "ros-" + d + "-rosbag2-storage-default-plugins";
  }
  return {};
}

/// Actionable install hint for an unavailable storage backend.
std::string storage_plugin_hint(const std::string & format) {
  const std::string package = storage_plugin_package(format);
  if (package.empty()) {
    return "check the rosbag2 storage plugin installation";
  }
  return "install " + package;
}

/// Monotonic nanoseconds, for measuring how long something took.
///
/// Deliberately not the wall clock that timestamps messages: the wall clock can
/// step backwards (NTP, a hypervisor resyncing a VM), and a recording's duration
/// then comes out negative and is reported as zero. That is not hypothetical -
/// it was observed here as a 220 ms backwards step inside a 0.5 s post-fault
/// window, which made the finalise log a completion timestamp 220 ms earlier
/// than the confirmation that opened the recording.
int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

/// Seconds from @p started_at_steady_ns until now, never negative.
///
/// This is the span the RECORDING was open, not the span of its content. The two
/// differ for a bag that stayed quiet, and the recording span is the one reported:
/// "the black box covered these seconds and nothing was published" is the useful
/// statement for an operator, an empty content span would be indistinguishable from
/// a broken artifact, and only this definition is available to every path without
/// timestamping each message in the post-roll write path. A post-fault-only bag
/// therefore reports ~duration_after_sec whether or not anything arrived.
///
/// Zero is returned only when no start time was ever recorded - a defensive value,
/// not the way an empty bag reports itself.
double span_sec_since(int64_t started_at_steady_ns) {
  if (started_at_steady_ns <= 0) {
    return 0.0;
  }
  const double span = static_cast<double>(steady_now_ns() - started_at_steady_ns) / 1e9;
  return span > 0.0 ? span : 0.0;
}

/// Serialises everything that reaches rosbag2's storage-plugin loader: a Writer's
/// construction, its open(), and its destruction. Nothing else belongs under it.
///
/// The racing state is PROCESS-GLOBAL, not per capture, which is why this is not a member.
/// class_loader keeps ONE registry of loaded libraries keyed by library path
/// (class_loader::impl::getLoadedLibraryVector()), so every Writer of a given format shares
/// one rcutils_shared_library_t handle regardless of which object, thread or RosbagCapture
/// instance opened it. Let one Writer's destructor unload that library while another loads
/// it and both run dlclose on the same handle: the winner closes it and zeroes the struct,
/// the loser's dlclose fails with "shared object not open" and then calls the now-null
/// allocator.deallocate. The fault lands in rcutils_unload_shared_library with RIP=0.
///
/// Measured standalone, outside this package, with threads doing nothing but open()/close()
/// on one format: 4 threads x 200 iterations crashed in 20 of 20 runs on mcap and failed in
/// 20 of 20 on sqlite3 - 15 of those ended in SIGSEGV and 2 more in an uncaught
/// class_loader::LibraryUnloadException reaching std::terminate (SIGABRT, not a segfault);
/// the remaining 3 finished all 200 iterations without a fatal end, but still logged a caught
/// plugin-load exception along the way, as did 13 of the 17 that crashed - 16 of the 20
/// sqlite3 runs logged at least one such exception in total. Neither backend's bug. The same
/// loops with this lock held over construction, open() and destruction ran 0 failures in
/// 112000 operations per backend.
///
/// open() has to be INSIDE the lock, not just the constructor and the destructor: the
/// constructor touches no loader, open() is what loads the plugin. Measured the same way, a
/// lock around construction and destruction only still leaked 2 failures in 32000
/// operations.
///
/// What it costs is what a concurrent open_bag_writer() waits behind, measured on one
/// workstation single-threaded: a close is ~0.37 ms for a bag with no messages (200
/// samples) and ~1.1 ms for a 256 MB one split at the default 50 MB per file (12 samples),
/// on top of a ~1.0-1.4 ms open. Closing flushes to the page cache and writes
/// metadata.yaml without fsync, which is why the size barely moves the figure; slow or
/// synchronous storage will cost more.
///
/// Deliberately never destroyed. A function-local static std::mutex would be destroyed
/// during static destruction, and a thread closing a bag at exit would then lock a destroyed
/// mutex, which reopens the exact window this exists to close. One leaked mutex for the life
/// of the process is the price.
///
/// Process-wide as far as this translation unit reaches: rosbag_capture.cpp is compiled once
/// into fault_manager_lib, so every RosbagCapture in the process shares this mutex. It
/// cannot cover a Writer opened by code outside this package.
std::mutex & plugin_mutex() {
  static std::mutex * m = new std::mutex;
  return *m;
}

/// Destroy a writer already taken out of active_writer_, under the plugin lock.
///
/// Every destruction site in this file goes through here and all of them have the same
/// shape: move the writer out of the member under writer_mutex_, RELEASE writer_mutex_,
/// then call this. Destroying it while writer_mutex_ is still held would order
/// writer_mutex_ before plugin_mutex(), and open_bag_writer() takes them the other way
/// round, which is a deadlock cycle.
void destroy_writer_under_plugin_lock(std::unique_ptr<rosbag2_cpp::Writer> & writer) {
  if (!writer) {
    return;
  }
  std::lock_guard<std::mutex> plock(plugin_mutex());
  writer.reset();
}

/// @p mib MiB in bytes, saturating at the largest uint64_t.
uint64_t mib_to_bytes(uint64_t mib) {
  constexpr uint64_t kMib = 1024ULL * 1024ULL;
  return mib > std::numeric_limits<uint64_t>::max() / kMib ? std::numeric_limits<uint64_t>::max() : mib * kMib;
}

/// Names the test capacity file. Read once, when the capture is built; never a parameter.
constexpr const char * kTestCapacityEnv = "ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE";

/// The absolute effective storage path: @p storage_path, or the system temp directory when it is empty.
std::filesystem::path storage_root(const std::string & storage_path, std::error_code & ec) {
  std::filesystem::path path(storage_path);
  if (storage_path.empty()) {
    path = std::filesystem::temp_directory_path(ec);
  }
  if (!ec) {
    path = std::filesystem::absolute(path, ec);
  }
  return path;
}

/// The nearest existing directory of @p path: a path not created yet is on the file system of its parent.
std::filesystem::path nearest_existing(std::filesystem::path path, std::error_code & ec) {
  while (!ec && !std::filesystem::exists(path, ec) && !ec && path.has_relative_path()) {
    path = path.parent_path();
  }
  return path;
}

/// @p value as int64_t, saturating at its largest value.
int64_t saturated_int64(uint64_t value) {
  return static_cast<int64_t>(std::min<uint64_t>(value, std::numeric_limits<int64_t>::max()));
}

/// Free bytes as the test capacity file sets them: the decimal capacity in @p capacity_file, read
/// now, less the sizes of the regular files under @p storage (symlinks not followed), below 0 when
/// they exceed it. Nothing when it fails; @p error then says why.
std::optional<int64_t> test_capacity_free_bytes(const std::string & capacity_file,
                                                const std::filesystem::path & storage, std::string & error) {
  std::ifstream in(capacity_file);
  if (!in) {
    error = "the file cannot be read";
    return std::nullopt;
  }
  std::ostringstream buffer;
  buffer << in.rdbuf();
  std::string text = buffer.str();
  const auto first = text.find_first_not_of(" \t\r\n");
  const auto last = text.find_last_not_of(" \t\r\n");
  text = first == std::string::npos ? std::string() : text.substr(first, last - first + 1);
  const bool digits = !text.empty() && std::all_of(text.begin(), text.end(), [](unsigned char c) {
    return std::isdigit(c) != 0;
  });
  uint64_t capacity = 0;
  try {
    capacity = digits ? std::stoull(text) : 0;
  } catch (const std::out_of_range &) {
    error = "'" + text + "' does not fit 64 bits";
    return std::nullopt;
  }
  if (!digits) {
    error = "'" + text + "' is not a decimal integer";
    return std::nullopt;
  }

  uint64_t used = 0;
  std::error_code ec;
  if (std::filesystem::exists(storage, ec)) {
    for (auto it = std::filesystem::recursive_directory_iterator(storage, ec);
         !ec && it != std::filesystem::recursive_directory_iterator(); it.increment(ec)) {
      std::error_code entry_ec;
      if (it->is_symlink(entry_ec) || !it->is_regular_file(entry_ec)) {
        continue;
      }
      // A file removed since the listing counts as gone.
      const auto size = it->file_size(entry_ec);
      if (!entry_ec) {
        used += size;
      }
    }
  }
  if (ec) {
    error = "the storage path cannot be walked: " + ec.message();
    return std::nullopt;
  }
  return saturated_int64(capacity) - saturated_int64(used);
}

/// Bound the probe reason so a verbose pluginlib error does not flood the log.
std::string truncate_reason(const std::string & reason, size_t max_len = 200) {
  if (reason.size() <= max_len) {
    return reason;
  }
  return reason.substr(0, max_len) + "...";
}

/// Custom deleter for rcutils_uint8_array_t that calls rcutils_uint8_array_fini
struct Uint8ArrayDeleter {
  void operator()(rcutils_uint8_array_t * array) const {
    if (array) {
      // Cleanup is best-effort - nothing meaningful to do if it fails during destruction
      [[maybe_unused]] rcutils_ret_t ret = rcutils_uint8_array_fini(array);
      delete array;
    }
  }
};

/// The fault manager's own records, as opposed to captured topics. By exact name: another
/// node's topic under /medkit/ is captured and filtered like any other.
bool is_medkit_record(const std::string & topic) {
  return std::find(RosbagCapture::kRecordTopics.begin(), RosbagCapture::kRecordTopics.end(), topic) !=
         RosbagCapture::kRecordTopics.end();
}

/// Entity mode writes only the faulting node's topics (+ /tf). An empty @p filter lets every topic through.
/// The four records are the fault's own context, never filtered out.
bool in_scope(const std::set<std::string> & filter, const std::string & topic) {
  return filter.empty() || filter.count(topic) > 0 || is_medkit_record(topic);
}

/// Wall-clock time just before the earliest of @p messages in scope, @p otherwise when there is none.
/// The earliest by timestamp: after a backward step of the wall clock that is not the first received.
int64_t just_before(const std::deque<BufferedMessage> & messages, const std::set<std::string> & filter,
                    int64_t otherwise) {
  std::optional<int64_t> earliest;
  for (const auto & message : messages) {
    if (in_scope(filter, message.topic)) {
      earliest = std::min(earliest.value_or(message.timestamp_ns), message.timestamp_ns);
    }
  }
  return earliest ? *earliest - 1 : otherwise;
}

/// Merge two sequences ordered by receipt into one. By the steady clock: after a step of the
/// wall clock timestamp_ns no longer gives the order the messages came in.
std::deque<BufferedMessage> merge_by_time(std::deque<BufferedMessage> a, std::deque<BufferedMessage> b) {
  if (b.empty()) {
    return a;
  }
  std::deque<BufferedMessage> merged;
  std::merge(std::make_move_iterator(a.begin()), std::make_move_iterator(a.end()), std::make_move_iterator(b.begin()),
             std::make_move_iterator(b.end()), std::back_inserter(merged),
             [](const BufferedMessage & x, const BufferedMessage & y) {
               return x.steady_ns < y.steady_ns;
             });
  return merged;
}

/// Create a properly-initialized SerializedBagMessage with RAII-safe memory management
/// @param topic Topic name for the message
/// @param timestamp_ns Timestamp in nanoseconds
/// @param src_msg Source serialized message to copy from
/// @param logger Logger for error reporting
/// @return Shared pointer to bag message, or nullptr on allocation failure
std::shared_ptr<rosbag2_storage::SerializedBagMessage> create_bag_message(const std::string & topic,
                                                                          int64_t timestamp_ns,
                                                                          const rcl_serialized_message_t & src_msg,
                                                                          const rclcpp::Logger & logger) {
  auto bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  bag_msg->topic_name = topic;
  // rosbag2 API changed in Iron: Humble uses time_stamp, Iron+ uses recv_timestamp/send_timestamp
#ifdef ROSBAG2_USE_OLD_TIMESTAMP_FIELD
  bag_msg->time_stamp = timestamp_ns;
#else
  bag_msg->recv_timestamp = timestamp_ns;
  bag_msg->send_timestamp = timestamp_ns;
#endif

  // Create serialized_data with custom deleter that calls rcutils_uint8_array_fini
  auto serialized_data = std::shared_ptr<rcutils_uint8_array_t>(new rcutils_uint8_array_t(), Uint8ArrayDeleter{});

  // Initialize with rcutils (RAII-safe allocation)
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  rcutils_ret_t ret = rcutils_uint8_array_init(serialized_data.get(), src_msg.buffer_length, &allocator);
  if (ret != RCUTILS_RET_OK) {
    RCLCPP_ERROR(logger, "Failed to allocate serialized message buffer (%zu bytes): %s", src_msg.buffer_length,
                 rcutils_get_error_string().str);
    rcutils_reset_error();
    return nullptr;
  }

  // Copy data
  memcpy(serialized_data->buffer, src_msg.buffer, src_msg.buffer_length);
  serialized_data->buffer_length = src_msg.buffer_length;

  bag_msg->serialized_data = serialized_data;
  return bag_msg;
}

}  // namespace

RosbagCapture::RosbagCapture(rclcpp::Node * node, FaultStorage * storage, const RosbagConfig & config,
                             const SnapshotConfig & snapshot_config, StorageProbeFn storage_probe,
                             const core::WallClock * wall_clock)
  : node_(node)
  , storage_(storage)
  , wall_clock_(wall_clock != nullptr ? wall_clock : &system_wall_clock_)
  , config_(config)
  , snapshot_config_(snapshot_config) {
  if (!node_) {
    throw std::invalid_argument("RosbagCapture requires a valid node pointer");
  }
  if (!storage_) {
    throw std::invalid_argument("RosbagCapture requires a valid storage pointer");
  }

  core::RosbagRetentionLimits limits;
  limits.max_bags_per_fault = config_.max_bags_per_fault;
  limits.max_total_bytes = config_.max_total_storage_mb * 1024 * 1024;
  limits.auto_cleanup = config_.auto_cleanup;
  own_log_sink_ = std::make_unique<ros2::RosLogSink>();
  const std::string logger_name = node_->get_logger().get_name();
  retention_ = std::make_shared<core::RosbagRetention>(*storage_, limits, *own_log_sink_, logger_name);
  retention_worker_ = std::make_shared<RetentionWorker>(*own_log_sink_, logger_name, RetentionWorker::Mode::kInline);
  init(std::move(storage_probe));
}

RosbagCapture::RosbagCapture(rclcpp::Node * node, FaultStorage * storage, const RosbagConfig & config,
                             const SnapshotConfig & snapshot_config, std::shared_ptr<core::RosbagRetention> retention,
                             std::shared_ptr<RetentionWorker> retention_worker, StorageProbeFn storage_probe)
  : node_(node)
  , storage_(storage)
  , wall_clock_(&system_wall_clock_)
  , config_(config)
  , snapshot_config_(snapshot_config)
  , retention_(std::move(retention))
  , retention_worker_(std::move(retention_worker)) {
  if (!node_) {
    throw std::invalid_argument("RosbagCapture requires a valid node pointer");
  }
  if (!storage_) {
    throw std::invalid_argument("RosbagCapture requires a valid storage pointer");
  }
  if (!retention_ || !retention_worker_) {
    throw std::invalid_argument("RosbagCapture requires a retention and a retention worker");
  }
  if (const char * capacity_file = std::getenv(kTestCapacityEnv); capacity_file != nullptr && *capacity_file != '\0') {
    capacity_file_ = capacity_file;
    RCLCPP_WARN(node_->get_logger(),
                "Free space is computed from %s (%s), not measured. This is a test setting; never set it on a robot.",
                capacity_file_.c_str(), kTestCapacityEnv);
  }
  init(std::move(storage_probe));
}

void RosbagCapture::init(StorageProbeFn storage_probe) {
  storage_probe_ = storage_probe ? std::move(storage_probe) : [this](const std::string & f) {
    return default_storage_probe(f);
  };

  if (!config_.enabled) {
    RCLCPP_INFO(node_->get_logger(), "RosbagCapture disabled");
    return;
  }

  // Resolve a usable storage backend without ever terminating the FaultManager:
  // an unavailable plugin (e.g. rosbag2_storage_mcap not installed) must degrade,
  // not crash. An unknown format string falls back to sqlite3. Neither backend is
  // privileged over the other: both mcap and sqlite3 are declared runtime
  // dependencies of this package, so whichever format is CONFIGURED, if its
  // plugin fails to load, resolution falls back to the OTHER one; if neither
  // backend works, disable capture and keep running (freeze-frame snapshots are
  // independent of rosbag).
  if (config_.format != "sqlite3" && config_.format != "mcap") {
    RCLCPP_WARN(node_->get_logger(), "Unknown rosbag storage format '%s'; using 'sqlite3'", config_.format.c_str());
    config_.format = "sqlite3";
  }

  if (auto probe_err = storage_probe_(config_.format)) {
    const std::string reason = truncate_reason(*probe_err);
    const std::string other_format = (config_.format == "sqlite3") ? "mcap" : "sqlite3";
    if (auto other_err = storage_probe_(other_format)) {
      // Both names are known here - the check above left `config_.format` as one
      // of the two formats - so this is a command line an operator can paste.
      const std::string packages = storage_plugin_package(config_.format) + " " + storage_plugin_package(other_format);
      RCLCPP_WARN(node_->get_logger(),
                  "No usable rosbag storage backend: '%s' (%s) and '%s' (%s) both failed to load; install %s. "
                  "Black-box rosbag capture disabled (freeze-frame snapshots still work)",
                  config_.format.c_str(), reason.c_str(), other_format.c_str(), truncate_reason(*other_err).c_str(),
                  packages.c_str());
      config_.enabled = false;
      return;
    }
    // The configured format is unavailable, whether it is the default (mcap) or
    // an explicit choice (including sqlite3): name the fix so an operator
    // relying on it - Foxglove/Lichtblick via mcap, or legacy tooling via
    // sqlite3 - is not silently downgraded without knowing what to install.
    RCLCPP_WARN(node_->get_logger(),
                "Rosbag storage format '%s' is unavailable (%s); %s. Falling back to '%s' for black-box capture",
                config_.format.c_str(), reason.c_str(), storage_plugin_hint(config_.format).c_str(),
                other_format.c_str());
    config_.format = other_format;
  }

  RCLCPP_INFO(node_->get_logger(), "RosbagCapture initialized (duration=%.1fs, after=%.1fs, lazy_start=%s, format=%s)",
              config_.duration_sec, config_.duration_after_sec, config_.lazy_start ? "true" : "false",
              config_.format.c_str());

  // Start immediately if not lazy_start
  if (!config_.lazy_start) {
    start();
  }
}

RosbagCapture::~RosbagCapture() {
  stop();
  // A post-fault timer or a confirmation that ran past stop() can have left one.
  close_waiting_recordings();

  // The worker drains its queue before it exits, so a recording that a post-fault
  // timer closed after stop() is still stored.
  {
    std::lock_guard<std::mutex> lock(store_mutex_);
    store_stopping_ = true;
  }
  store_cv_.notify_all();
  if (store_thread_.joinable()) {
    store_thread_.join();
  }

  // Whatever stop() did not close is closed here, explicitly, rather than left to
  // implicit member destruction - which would run ~Writer under no lock at all and
  // is the one destruction site in this class that cannot be found by looking for
  // a reset(). It is reachable: stop() returns early when the capture was never
  // started or is already stopped, and a confirmation that read running_ as true
  // just before stop() cleared it can still install a writer after
  // finalize_post_fault_recording() has been and gone. Normally a no-op.
  std::unique_ptr<rosbag2_cpp::Writer> closing_writer;
  {
    std::lock_guard<std::mutex> wlock(writer_mutex_);
    closing_writer = std::move(active_writer_);
    created_topics_.clear();
  }
  destroy_writer_under_plugin_lock(closing_writer);
}

void RosbagCapture::start() {
  if (!config_.enabled || running_.load()) {
    return;
  }

  init_subscriptions();
  running_.store(true);

  RCLCPP_INFO(node_->get_logger(), "RosbagCapture started with %zu topic subscriptions", subscriptions_.size());
}

void RosbagCapture::stop() {
  if (!running_.load()) {
    return;
  }

  running_.store(false);

  // A post-roll in flight owns an open writer and a bag that has no metadata row
  // yet. Finalise it instead of just cancelling the timer: the faults of that
  // burst keep their black box, the writer is closed, and the recording state is
  // cleared so a confirmation after a restart opens its own bag rather than
  // attaching to a recording whose timer is gone.
  finalize_post_fault_recording();
  close_waiting_recordings();
  wait_for_stored_recordings();

  if (discovery_retry_timer_) {
    discovery_retry_timer_->cancel();
    {
      std::lock_guard<std::mutex> lock(node_ops_mutex_);
      discovery_retry_timer_.reset();
    }
  }

  // Clear subscriptions. Destroying them mutates the node just as creating them
  // does, so it takes the same lock.
  {
    std::lock_guard<std::mutex> lock(node_ops_mutex_);
    subscriptions_.clear();
  }
  subscribed_topics_.clear();

  // Clear buffer
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    message_buffer_.clear();
    buffer_bytes_ = 0;
    latched_samples_.clear();
    latched_bytes_ = 0;
  }

  RCLCPP_INFO(node_->get_logger(), "RosbagCapture stopped");
}

bool RosbagCapture::is_running() const {
  return running_.load();
}

void RosbagCapture::wait_for_stored_recordings() {
  std::unique_lock<std::mutex> lock(store_mutex_);
  store_cv_.wait(lock, [this]() {
    return store_queue_.empty() && !store_busy_;
  });
}

void RosbagCapture::enqueue_closed_recording(ClosedRecording recording) {
  {
    std::lock_guard<std::mutex> lock(store_mutex_);
    store_queue_.push_back(std::move(recording));
    if (!store_thread_.joinable()) {
      store_thread_ = std::thread([this]() {
        store_worker_loop();
      });
    }
  }
  store_cv_.notify_all();
}

void RosbagCapture::store_worker_loop() {
  std::unique_lock<std::mutex> lock(store_mutex_);
  while (true) {
    store_cv_.wait(lock, [this]() {
      return !store_queue_.empty() || store_stopping_;
    });
    if (store_queue_.empty()) {
      return;
    }
    ClosedRecording recording = std::move(store_queue_.front());
    store_queue_.pop_front();
    store_busy_ = true;
    lock.unlock();
    store_closed_recording(recording);
    {
      std::lock_guard<std::mutex> plock(pending_mutex_);
      pending_bytes_.erase(recording.bag_path);
    }
    lock.lock();
    store_busy_ = false;
    store_cv_.notify_all();
  }
}

void RosbagCapture::on_fault_prefailed(const FaultId & id) {
  const std::string & fault_code = id.fault_code;
  if (!config_.enabled) {
    return;
  }

  // Start buffer if lazy_start and not already running
  if (config_.lazy_start && !running_.load()) {
    RCLCPP_INFO(node_->get_logger(), "RosbagCapture starting on PREFAILED for fault '%s'", fault_code.c_str());
    start();
  }
}

bool RosbagCapture::is_current_recording_primary(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
  return recording_post_fault_.load() && id == current_fault_id_;
}

bool RosbagCapture::is_in_current_recording(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
  return recording_post_fault_.load() && recorded_frames_.count(id) > 0;
}

std::optional<std::vector<BufferedMessage>>
RosbagCapture::attach_to_active_recording(const FaultId & id, const std::set<std::string> & entity_topics,
                                          uint64_t generation) {
  const std::string & fault_code = id.fault_code;
  std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
  if (!recording_post_fault_.load()) {
    return std::nullopt;
  }
  // A code already in the recording confirms a new episode: a delete action whose detach missed it
  // (a removal that threw, a heal before the post-roll was published) must not drop that row.
  if (id == current_fault_id_ || attached_fault_ids_.count(id) > 0) {
    recording_generations_[id] = generation;
    return std::vector<BufferedMessage>{};
  }
  // Cap the attachment set: a flapping detector must not grow it without bound
  // between two post-roll windows. Past the cap the burst is already recorded,
  // only the per-fault lookup key is missing.
  if (attached_fault_ids_.size() >= kMaxAttachedFaults) {
    RCLCPP_WARN(node_->get_logger(), "Post-fault recording already covers %zu faults, not attaching '%s'",
                attached_fault_ids_.size(), fault_code.c_str());
    // Widened anyway. What the cap withholds is the lookup key, not the data - and in
    // entity mode returning here withheld the data too, because the recording never
    // learned this fault's topics and should_capture_topic() then dropped every one of
    // its messages. The bag is the burst's black box either way.
    return widen_capture_filter_for(id, entity_topics);
  }
  attached_fault_ids_.insert(id);
  recording_generations_[id] = generation;
  RCLCPP_INFO(node_->get_logger(), "Fault '%s' confirmed during post-fault recording, attaching it to bag for '%s'",
              fault_code.c_str(),
              current_fault_id_.fault_code.empty() ? "<cleared primary>" : current_fault_id_.fault_code.c_str());
  return widen_capture_filter_for(id, entity_topics);
}

void RosbagCapture::detach_from_active_recording(const FaultId & id) {
  std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
  if (!recording_post_fault_.load()) {
    return;
  }
  attached_fault_ids_.erase(id);
  recorded_frames_.erase(id);
  recording_generations_.erase(id);
  if (id == current_fault_id_) {
    current_fault_id_ = FaultId{};
  }
}

std::vector<BufferedMessage> RosbagCapture::widen_capture_filter_for(const FaultId & id,
                                                                     const std::set<std::string> & topics) {
  const std::string & fault_code = id.fault_code;
  // Entity mode scoped the in-flight writes to the first fault's topics; an
  // attached fault needs its own topics in the bag from the attach onwards, or
  // its row would serve a recording with none of its data. Union them in, and
  // degrade to writing everything when its scope cannot be resolved.
  //
  // The topics arrive resolved. Resolving them here would mean reading the fault
  // store and enumerating the ROS graph while the caller holds
  // post_fault_timer_mutex_, which the finalise of the very window being attached to
  // must also take - a stalled store would then extend that window by however long
  // it stalls, and the recording would keep taking messages past duration_after_sec.
  if (config_.topics != "entity") {
    return {};
  }
  // Read before the filter is widened: a newer message of the same topic, written directly from
  // then on, must not get an earlier time than the retained one.
  const int64_t attached_at_ns = wall_clock_->now_ns();
  std::set<std::string> before;
  {
    std::lock_guard<std::mutex> lock(capture_topics_mutex_);
    if (active_capture_topics_.empty()) {
      return {};  // already writing everything
    }
    before = active_capture_topics_;
    if (topics.empty()) {
      RCLCPP_WARN(node_->get_logger(),
                  "Entity scope unresolved for attached fault '%s'; widening the recording to all topics",
                  fault_code.c_str());
      active_capture_topics_.clear();
    } else {
      active_capture_topics_.insert(topics.begin(), topics.end());
    }
  }

  // A latched topic that just came into scope may never publish again. Read after the
  // filter is widened: a sample arriving right now may be written twice, never missed.
  std::vector<BufferedMessage> latched;
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    latched = latched_missing_from({}, topics);
  }
  latched.erase(std::remove_if(latched.begin(), latched.end(),
                               [&before](const BufferedMessage & sample) {
                                 return before.count(sample.topic) > 0;
                               }),
                latched.end());
  for (auto & sample : latched) {
    sample.timestamp_ns = attached_at_ns;
  }
  return latched;
}

void RosbagCapture::on_fault_confirmed(const FaultId & id) {
  const std::string & fault_code = id.fault_code;
  if (!config_.enabled || !running_.load()) {
    return;
  }

  // Read before the code joins a recording: a delete action from now on releases its row.
  const uint64_t generation = retention_->delete_generation(id);

  // Resolved before any lock is taken, and once for both users below. It reads the
  // fault store - whose busy timeout is five seconds - and enumerates the ROS graph
  // per topic. Done while holding post_fault_timer_mutex_, as the attach path used
  // to, that work blocks the finalise of the very window being attached to: the
  // guard stays true, messages keep entering the bag, and the recording overruns
  // duration_after_sec by however long the store stalls.
  std::set<std::string> entity_topics;
  if (config_.topics == "entity" && !is_current_recording_primary(id)) {
    entity_topics = compute_entity_topics(id);
  }
  // Same reason: it reads the store. A level-triggered reporter re-confirms a fault
  // the running recording already serves for as long as it fails; that recording has
  // its record, so a repeat costs no store read and adds no duplicate.
  // The graph snapshot goes with it, on the same terms (it enumerates the graph).
  std::optional<FreezeFrameRecord> freeze_frame;
  std::optional<BufferedMessage> topology;
  if (!is_in_current_recording(id)) {
    freeze_frame = make_freeze_frame_record(id);
    topology = make_topology_message(fault_code, "confirm");
  }
  const auto write_confirm_records = [this, &freeze_frame, &topology]() {
    if (freeze_frame) {
      write_record(freeze_frame->message);
      write_record(*topology);
    }
  };

  // Faults arrive in bursts from one root cause, so a confirmation landing inside
  // an in-flight post-roll is exactly the correlated fault whose black box matters
  // most. It shares the recording window, so attach it to the running bag instead
  // of leaving it with no recording at all.
  if (const auto latched = attach_to_active_recording(id, entity_topics, generation)) {
    // Its confirmation record goes into the bag it now shares, ahead of the retained samples,
    // which can take a while. If the window closed since, only the records are missing.
    write_confirm_records();
    if (freeze_frame) {
      std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
      if (recording_post_fault_.load()) {
        recorded_frames_[id] = freeze_frame->captured_at_ns;
      }
    }
    // Written with post_fault_timer_mutex_ released: up to half of max_buffer_mb, and the
    // finalise and a clear wait for that mutex. Once the window ends the rest is left out, or
    // this loop would keep taking writer_mutex_ ahead of the finalise. Confirmations are
    // serialised, so no other bag can open meanwhile.
    for (const auto & sample : *latched) {
      if (!recording_post_fault_.load()) {
        break;
      }
      write_latched(sample, sample.timestamp_ns);
    }
    return;
  }
  // The fault was in the running recording when checked above, but that window
  // closed before the attach: this confirm opens a bag of its own, which needs both.
  if (!freeze_frame) {
    freeze_frame = make_freeze_frame_record(id);
    topology = make_topology_message(fault_code, "confirm");
  }

  // A recording the store would drop anyway must not take the history the next fault needs.
  if (!quota_admits_recording(id, entity_topics) || !floor_admits_recording(id)) {
    return;
  }

  RCLCPP_INFO(node_->get_logger(), "RosbagCapture: fault '%s' confirmed, flushing buffer to bag", fault_code.c_str());

  // In "entity" mode, narrow the broadly-buffered messages to the faulting node's
  // topics. Sets the filter used by flush_to_bag() and the post-fault write path.
  resolve_entity_topics(fault_code, std::move(entity_topics));

  // The rings age out only when a report arrives, so cut them to the window here: before
  // the bag is opened, or a slow open would cost the reports of the window.
  {
    std::lock_guard<std::mutex> lock(reports_mutex_);
    drop_aged_reports_locked();
  }

  // What arrives from here on must reach this bag, however slow the storage is.
  std::optional<KeepArrivals> keep_arrivals;
  if (config_.duration_after_sec > 0.0) {
    keep_arrivals.emplace(*this);
  }

  // Flush buffer to bag
  auto flush = flush_to_bag(fault_code);
  std::string bag_path;
  switch (flush.status) {
    case FlushStatus::kOk:
      bag_path = std::move(flush.bag_path);
      break;

    case FlushStatus::kEmptyBuffer: {
      // The boundary case: this fault confirmed right after the previous post-fault
      // window finalised, so the ring buffer holds nothing - the earlier flush moved
      // the whole deque out and every message published during that window went
      // straight into its bag. The post-failure data is exactly what a burst's later
      // fault needs, so open a recording anyway and let the normal post-roll fill it.
      if (config_.duration_after_sec <= 0.0) {
        // No window to record into, and no history to write: nothing can be captured.
        RCLCPP_WARN(node_->get_logger(),
                    "No data buffered for fault '%s' and no post-fault window configured, no bag created",
                    fault_code.c_str());
        return;
      }
      auto opened = open_bag_writer(fault_code);
      if (!opened) {
        RCLCPP_WARN(node_->get_logger(), "Failed to create bag file for fault '%s'", fault_code.c_str());
        return;
      }
      bag_path = std::move(*opened);
      recording_started_at_ns_.store(steady_now_ns());
      write_latched_to_empty_bag();
      RCLCPP_INFO(node_->get_logger(), "No pre-fault data buffered for fault '%s' - recording post-fault window only",
                  fault_code.c_str());
      break;
    }

    case FlushStatus::kIoError:
      // Never open a post-roll on top of an I/O failure: it would hold an unusable
      // writer open for the whole window and then store a row for a bag that the
      // failed flush already removed.
      RCLCPP_WARN(node_->get_logger(), "Failed to create bag file for fault '%s'", fault_code.c_str());
      return;
  }

  // The writer is open on every path that reaches here. Written directly, not
  // through the flush, so it is never history and never entity-filtered.
  write_confirm_records();

  // If duration_after_sec > 0, continue recording
  if (config_.duration_after_sec > 0.0) {
    // What arrived while the bag was opened and flushed is in the ring buffer: the
    // moment of the fault itself. So are the reports, in their rings. Most of it goes here, with no lock held across
    // the writes, so little is left for the switch under the lock below.
    write_arrived_messages(/*then_write_directly=*/false);

    // Create timer for post-fault recording. The recording state is published
    // under the same lock attach_to_active_recording() takes, so a concurrent
    // confirmation either attaches to this bag or starts its own - never both.
    {
      std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
      current_fault_id_ = id;
      current_bag_path_ = bag_path;
      attached_fault_ids_.clear();
      recorded_frames_ = {{id, freeze_frame->captured_at_ns}};
      recording_generations_ = {{id, generation}};
      write_arrived_messages(/*then_write_directly=*/true);
      arm_post_fault_timer();
    }

    RCLCPP_DEBUG(node_->get_logger(), "Recording %.1fs more after fault confirmation", config_.duration_after_sec);
  } else {
    // No post-fault recording, close writer and finalize immediately
    std::unique_ptr<rosbag2_cpp::Writer> closing_writer;
    double recording_span_sec = 0.0;
    {
      std::lock_guard<std::mutex> wlock(writer_mutex_);
      // Measured before the close below, not after: dropping the last
      // reference runs ~Writer, which flushes the bag and writes
      // metadata.yaml, and that only returns once the I/O is done - so
      // measuring after would charge the close to the recording, which is
      // exactly what the finalise path is careful not to do.
      closing_writer = std::move(active_writer_);
      created_topics_.clear();
      recording_span_sec = span_sec_since(recording_started_at_ns_.exchange(0));
    }
    {
      std::lock_guard<std::mutex> lock(capture_topics_mutex_);
      active_capture_topics_.clear();
    }
    const int64_t created_at_ns = wall_clock_->now_ns();
    std::optional<EndedRecording> to_close;
    bool waits = false;
    {
      std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
      std::map<FaultId, int64_t> frames{{id, freeze_frame->captured_at_ns}};
      waits = !snapshots_running_for_locked(frames).empty();
      if (waits) {
        {
          std::lock_guard<std::mutex> plock(pending_mutex_);
          pending_bytes_[bag_path] = recording_bytes_.exchange(0);
        }
        ClosedRecording recording{bag_path, id, {}, {{id, generation}}, recording_span_sec, created_at_ns};
        to_close = hold_for_snapshots_locked({std::move(closing_writer), std::move(recording), std::move(frames), {}});
      }
    }
    if (waits) {
      if (to_close) {
        close_ended_recording(std::move(*to_close));
      }
      return;
    }
    // Closed outside writer_mutex_ and under plugin_mutex() instead. Both halves
    // of that matter. Keeping the close off writer_mutex_ was the original
    // author's call and the reason still holds: flush + the metadata.yaml write
    // are real I/O, and writer_mutex_ is what message_callback takes for every
    // post-fault message, so a close held under it stalls the capture's own write
    // path. What running the close unsynchronized cost instead was safety:
    // ~Writer can unload the storage plugin's shared library while another Writer
    // for the same format is loading it, anywhere in the process. plugin_mutex()
    // orders exactly those two against each other and nothing else - see its
    // definition for the crash and the measurements. The cost is paid by a
    // concurrent open_bag_writer(), which now waits behind this close.
    destroy_writer_under_plugin_lock(closing_writer);
    // The size is measured after the close: metadata.yaml exists only once the
    // writer is gone, and nothing here still needs either lock.

    write_manifest(bag_path, created_at_ns);
    size_t bag_size = calculate_bag_size(bag_path);

    RosbagFileInfo info;
    info.fault_code = fault_code;
    info.owner = id.owner;
    info.recording_id = rosbag_recording_id(bag_path);
    info.file_path = bag_path;
    info.format = config_.format;
    // The span the recording was open, not the configured window: a buffer that
    // held less than duration_sec of history would otherwise be advertised as a
    // full one. Exchanged without post_fault_timer_mutex_ above, unlike the finalize
    // path, and safe for a different reason: no post-roll state was published for
    // this recording, so no finalise can be running for it, and confirmations are
    // serialised against each other by the node-level rosbag mutex.
    info.duration_sec = recording_span_sec;
    info.size_bytes = bag_size;
    info.created_at_ns = created_at_ns;

    if (store_rows_or_discard_bag({info}, bag_path, {{id, generation}})) {
      RCLCPP_INFO(node_->get_logger(), "Bag file created: %s (%.2f MB)", bag_path.c_str(),
                  static_cast<double>(bag_size) / (1024.0 * 1024.0));
    }
  }
}

void RosbagCapture::on_fault_cleared(const FaultId & id) {
  const std::string & fault_code = id.fault_code;
  if (!config_.enabled) {
    return;
  }

  // Called from the clear service, where a throw terminates the process. The retention orders this
  // removal against a store in progress and makes the only decision of this clear. The directories
  // go on the retention worker: one line per removed recording, then one line for the fault once all
  // of them are gone.
  try {
    auto removal = retention_->on_fault_cleared(id);
    if (!removal.deletes) {
      RCLCPP_DEBUG(node_->get_logger(), "Fault '%s' cleared; keeping its recordings", fault_code.c_str());
      return;
    }
    // A fault of the in-flight burst has no row yet: drop it from the recording
    // state so the finalize never writes one. A leftover row for a cleared fault
    // would keep the shared bag referenced forever and break the burst's cleanup.
    detach_from_active_recording(id);
    if (removal.removed_rows == 0) {
      return;
    }
    if (removal.unlink_paths.empty()) {
      // A sibling of the burst still names the bag: the rows are gone and no directory is.
      RCLCPP_INFO(node_->get_logger(), "Auto-cleanup: deleted bag file for fault '%s'", fault_code.c_str());
      return;
    }
    // The job runs on the worker, so the worker outlives it.
    retention_worker_->post("clear", [worker = retention_worker_.get(), logger = node_->get_logger(), fault_code,
                                      freed = std::move(removal.unlink_paths)]() {
      bool removed_all = true;
      for (const auto & recording : freed) {
        removed_all = worker->remove_recording(recording) && removed_all;
      }
      if (removed_all) {
        RCLCPP_INFO(logger, "Auto-cleanup: deleted bag file for fault '%s'", fault_code.c_str());
      }
    });
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Auto-cleanup of the bag for fault '%s' failed: %s", fault_code.c_str(), e.what());
  }
}

bool RosbagCapture::on_fault_healed(const FaultId & id) {
  const std::string & fault_code = id.fault_code;
  if (!config_.enabled) {
    return false;
  }

  // Called from the report service under the core mutex: no throw, and the directories go on the worker.
  // The retention makes the only decision of this heal.
  try {
    auto removal = retention_->on_fault_healed(id);
    if (!removal.deletes) {
      RCLCPP_DEBUG(node_->get_logger(), "Fault '%s' healed; keeping its recordings", fault_code.c_str());
      return false;
    }
    // As the clear: a fault that heals inside its post-fault window gets no row in that recording.
    detach_from_active_recording(id);
    if (removal.removed_rows == 0) {
      return true;
    }
    if (removal.unlink_paths.empty()) {
      // A sibling of the burst still names each recording: the rows are gone and no directory is.
      RCLCPP_INFO(node_->get_logger(), "Heal cleanup: deleted the recordings of fault '%s'", fault_code.c_str());
      return true;
    }
    // The job runs on the worker, so the worker outlives it.
    retention_worker_->post("heal", [worker = retention_worker_.get(), logger = node_->get_logger(), fault_code,
                                     freed = std::move(removal.unlink_paths)]() {
      bool removed_all = true;
      for (const auto & recording : freed) {
        removed_all = worker->remove_recording(recording) && removed_all;
      }
      if (removed_all) {
        RCLCPP_INFO(logger, "Heal cleanup: deleted the recordings of fault '%s'", fault_code.c_str());
      }
    });
    return true;
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Heal cleanup of the recordings of fault '%s' failed: %s", fault_code.c_str(),
                e.what());
    // The retention catches a failed decision itself, so a throw comes after the decision to delete.
    return true;
  }
}

void RosbagCapture::init_subscriptions() {
  // Broad modes ("all"/"auto"/"entity") capture whatever is on the graph, so the
  // subscribe set must keep growing as publishers appear after startup (dynamic
  // capture). Fixed modes (config/explicit/list) have a closed set known up front.
  dynamic_discovery_ = (config_.topics == "all" || config_.topics == "auto" || config_.topics == "entity");

  subscriptions_.clear();
  subscribed_topics_.clear();
  unloadable_types_.clear();

  // Track topics that couldn't be subscribed yet (type not discoverable)
  std::vector<std::string> pending_topics;
  subscribe_names_ = resolve_topics();
  for ([[maybe_unused]] const auto & [topic, subscribe_name] : subscribe_names_) {
    if (!try_subscribe_topic(topic)) {
      pending_topics.push_back(topic);
    }
  }

  // Run the discovery timer when there are type-pending topics OR we need to keep
  // picking up newly-appeared topics in a broad mode.
  if ((dynamic_discovery_ || !pending_topics.empty()) && !discovery_retry_timer_) {
    pending_topics_ = pending_topics;
    discovery_retry_count_ = 0;
    std::lock_guard<std::mutex> lock(node_ops_mutex_);
    discovery_retry_timer_ = node_->create_wall_timer(std::chrono::milliseconds(500), [this]() {
      discovery_retry_callback();
    });
  }
}

bool RosbagCapture::try_subscribe_topic(const std::string & topic) {
  std::string msg_type = get_topic_type(topic);
  if (msg_type.empty()) {
    RCLCPP_DEBUG(node_->get_logger(), "Cannot determine type for topic '%s', will retry", topic.c_str());
    return false;
  }
  return subscribe_with_type(topic, msg_type);
}

bool RosbagCapture::subscribe_with_type(const std::string & topic, const std::string & msg_type) {
  const auto known_name = subscribe_names_.find(topic);
  const std::string & sub_name = known_name == subscribe_names_.end() ? topic : known_name->second;

  // A type this process cannot load (its message package is not installed here)
  // fails the same way on every try. The discovery timer retries unsubscribed
  // topics every 500 ms for the whole run in the broad modes, so retrying it
  // would log the same WARN twice a second per topic, forever. Retry only when
  // the topic's type changes, or when start() runs again (a fault manager restart).
  // In the fixed modes the bounded retry gives up on the topic after 10 s anyway.
  const auto known = unloadable_types_.find(topic);
  if (known != unloadable_types_.end() && known->second == msg_type) {
    RCLCPP_DEBUG(node_->get_logger(), "Not retrying '%s': its type %s could not be subscribed", topic.c_str(),
                 msg_type.c_str());
    return false;
  }

  // Cache the topic type
  {
    std::lock_guard<std::mutex> lock(topic_types_mutex_);
    topic_types_[topic] = msg_type;
  }

  try {
    rclcpp::QoS qos = config_.qos_match ? resolve_topic_qos(sub_name) : rclcpp::QoS(rclcpp::SensorDataQoS());

    const bool latched = qos.durability() == rclcpp::DurabilityPolicy::TransientLocal;
    auto callback = [this, topic, msg_type, latched](const std::shared_ptr<const rclcpp::SerializedMessage> & msg) {
      message_callback(topic, msg_type, msg, latched);
    };

    // create_generic_subscription mutates the node; this runs from start() and from
    // the executor's discovery timer, so it is serialised with the other node ops.
    rclcpp::GenericSubscription::SharedPtr subscription;
    {
      std::lock_guard<std::mutex> lock(node_ops_mutex_);
      subscription = node_->create_generic_subscription(sub_name, msg_type, qos, callback);
    }
    subscriptions_.push_back(subscription);
    subscribed_topics_.insert(topic);
    unloadable_types_.erase(topic);

    RCLCPP_INFO(node_->get_logger(), "Subscribed to '%s' (%s) for rosbag capture", topic.c_str(), msg_type.c_str());
    return true;

  } catch (const std::exception & e) {
    unloadable_types_[topic] = msg_type;
    RCLCPP_WARN(node_->get_logger(),
                "Failed to create subscription for '%s': %s. Not recording it, and not retrying while its type "
                "stays %s",
                topic.c_str(), e.what(), msg_type.c_str());
    return false;
  }
}

void RosbagCapture::discovery_retry_callback() {
  if (!running_.load()) {
    if (discovery_retry_timer_) {
      discovery_retry_timer_->cancel();
      std::lock_guard<std::mutex> lock(node_ops_mutex_);
      discovery_retry_timer_.reset();
    }
    return;
  }

  if (dynamic_discovery_) {
    // Re-resolve the broad set every tick and subscribe to anything new, so topics
    // whose publishers come up after startup are captured. Runs for the capture's
    // lifetime; already-subscribed topics are skipped cheaply.
    for ([[maybe_unused]] const auto & [topic, subscribe_name] : resolve_topics()) {
      if (subscribed_topics_.count(topic) == 0) {
        try_subscribe_topic(topic);
      }
    }
    return;
  }

  // Fixed modes: bounded retry of the initially type-pending topics only.
  discovery_retry_count_++;
  constexpr int max_retries = 20;  // 10 seconds total (20 * 500ms)

  std::vector<std::string> still_pending;
  for (const auto & topic : pending_topics_) {
    if (!try_subscribe_topic(topic)) {
      still_pending.push_back(topic);
    }
  }
  pending_topics_ = still_pending;

  if (pending_topics_.empty()) {
    RCLCPP_INFO(node_->get_logger(), "All topics subscribed after %d retries", discovery_retry_count_);
    discovery_retry_timer_->cancel();
    {
      std::lock_guard<std::mutex> lock(node_ops_mutex_);
      discovery_retry_timer_.reset();
    }
  } else if (discovery_retry_count_ >= max_retries) {
    RCLCPP_WARN(node_->get_logger(), "Giving up on %zu topics after %d retries: ", pending_topics_.size(), max_retries);
    for (const auto & topic : pending_topics_) {
      RCLCPP_WARN(node_->get_logger(), "  - %s", topic.c_str());
    }
    discovery_retry_timer_->cancel();
    {
      std::lock_guard<std::mutex> lock(node_ops_mutex_);
      discovery_retry_timer_.reset();
    }
    pending_topics_.clear();
  }
}

void RosbagCapture::message_callback(const std::string & topic, const std::string & msg_type,
                                     const std::shared_ptr<const rclcpp::SerializedMessage> & msg, bool latched) {
  if (!running_.load()) {
    return;
  }

  // Wall clock, not sim time: the bag records when each message arrived.
  const int64_t timestamp_ns = wall_clock_->now_ns();

  bool to_open_bag = recording_post_fault_.load();
  if (!to_open_bag || latched) {
    BufferedMessage buffered;
    buffered.topic = topic;
    buffered.message_type = msg_type;
    buffered.serialized_data = std::make_shared<rclcpp::SerializedMessage>(*msg);
    buffered.timestamp_ns = timestamp_ns;
    buffered.steady_ns = steady_now_ns();
    const size_t msg_bytes = buffered.serialized_data->size();

    std::lock_guard<std::mutex> lock(buffer_mutex_);
    // Asked again under the lock write_arrived_messages() takes the last of the
    // buffer under: a message buffered after that would miss the open bag.
    to_open_bag = recording_post_fault_.load();
    if (latched) {
      retain_latched(buffered);
    }
    if (!to_open_bag) {
      buffer_bytes_ += msg_bytes;
      message_buffer_.push_back(std::move(buffered));
    }
  }

  // During post-fault recording, write directly to bag (no buffering)
  if (to_open_bag) {
    // Entity mode: keep the post-fault stream scoped to the same topics as the flush
    if (!should_capture_topic(topic)) {
      return;
    }
    std::lock_guard<std::mutex> wlock(writer_mutex_);
    try {
      write_to_open_bag(topic, msg_type, timestamp_ns, *msg);
    } catch (const std::exception & e) {
      rclcpp::Clock clock(*node_->get_clock());
      RCLCPP_WARN_THROTTLE(node_->get_logger(), clock, 1000, "Failed to write post-fault message: %s", e.what());
    }
    return;
  }

  // Prune old messages
  prune_buffer();
}

void RosbagCapture::record_fault_report(const std::string & fault_code, bool failed, uint8_t severity,
                                        const std::string & description, const std::string & source_id) {
  if (!config_.enabled) {
    return;
  }
  const int64_t timestamp_ns = wall_clock_->now_ns();

  std_msgs::msg::String text;
  text.data = nlohmann::json{{"fault_code", fault_code},
                             {"event", failed ? "FAILED" : "PASSED"},
                             {"severity", severity},
                             {"description", cut_to_json_bytes(description, kMaxReportDescriptionBytes)},
                             {"source_id", cut_to_json_bytes(source_id, kMaxReportSourceIdBytes)},
                             {"stamp_ns", timestamp_ns}}
                  .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  static const rclcpp::Serialization<std_msgs::msg::String> serializer;
  serializer.serialize_message(&text, serialized.get());

  BufferedMessage report;
  report.topic = kFaultEventsTopic;
  report.message_type = "std_msgs/msg/String";
  report.serialized_data = std::move(serialized);
  report.timestamp_ns = timestamp_ns;
  report.steady_ns = steady_now_ns();

  // Inside a post-fault window the report belongs to the open bag, as every
  // subscribed topic's message does. If the window closed under us, hold it: the
  // report is then pre-fault history for the next recording.
  if (recording_post_fault_.load() && write_record(report)) {
    return;
  }
  if (!hold_report(fault_code, failed, report)) {
    // The window opened since the check above, and its start already took the held reports.
    write_record(report);
  }
}

bool RosbagCapture::hold_report(const std::string & fault_code, bool failed, const BufferedMessage & report) {
  bool keep_all = false;
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    keep_all = keep_arrivals_;
  }
  std::lock_guard<std::mutex> lock(reports_mutex_);
  // Asked under the lock take_reports() takes: a report held after that would miss the open bag.
  if (recording_post_fault_.load()) {
    return false;
  }
  // Age out every code first, so a code that stopped reporting does not hold its
  // last reports (or its map entry, and so a place under kMaxReportCodes) forever.
  if (!keep_all) {
    drop_aged_reports_locked();
  }
  auto found = report_rings_.find(fault_code);
  if (found == report_rings_.end()) {
    if (report_rings_.size() >= kMaxReportCodes) {
      if (!report_codes_capped_.exchange(true)) {
        RCLCPP_WARN(node_->get_logger(),
                    "Reports of more than %zu fault codes in the last %.1fs: codes that reported longest ago lose "
                    "theirs, codes with only PASSED reports first (warned once)",
                    kMaxReportCodes, config_.duration_sec);
      }
      // Codes with only PASSED reports go first: a source that sends one for every healthy code can
      // fill the rings by itself, before or after the report that confirms a fault.
      const auto oldest =
          std::min_element(report_rings_.begin(), report_rings_.end(), [](const auto & a, const auto & b) {
            const bool a_failed = a.second.holds_failed();
            const bool b_failed = b.second.holds_failed();
            return a_failed != b_failed ? b_failed
                                        : a.second.reports.back().steady_ns < b.second.reports.back().steady_ns;
          });
      if (!failed && oldest->second.holds_failed()) {
        return true;
      }
      report_rings_.erase(oldest);
    }
    found = report_rings_.emplace(fault_code, ReportRing{}).first;
  }
  auto & ring = found->second;
  ring.reports.push_back(report);
  if (failed) {
    ring.last_failed_steady_ns = report.steady_ns;
  }
  if (ring.reports.size() > kMaxReportsPerCode) {
    ring.reports.pop_front();
  }
  return true;
}

void RosbagCapture::drop_aged_reports_locked() {
  // Steady clock, as in prune_buffer(): a step of the wall clock must not cost the reports.
  const int64_t cutoff_ns = steady_now_ns() - static_cast<int64_t>(config_.duration_sec * 1e9);
  for (auto it = report_rings_.begin(); it != report_rings_.end();) {
    auto & ring = it->second.reports;
    while (!ring.empty() && ring.front().steady_ns < cutoff_ns) {
      ring.pop_front();
    }
    it = ring.empty() ? report_rings_.erase(it) : std::next(it);
  }
}

RosbagCapture::SnapshotRun::SnapshotRun(RosbagCapture & capture, const std::string & fault_code) : capture_(capture) {
  std::lock_guard<std::mutex> lock(capture_.post_fault_timer_mutex_);
  run_ = ++capture_.last_snapshot_run_;
  capture_.snapshot_runs_.emplace(run_, fault_code);
}

RosbagCapture::SnapshotRun::~SnapshotRun() {
  try {
    capture_.finish_snapshot(run_);
  } catch (const std::exception & e) {
    RCLCPP_WARN(capture_.node_->get_logger(), "Failed to finish a snapshot for its recording: %s", e.what());
  }
}

void RosbagCapture::finish_snapshot(uint64_t run) {
  std::set<FaultId> served;
  {
    std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
    const std::string & code = snapshot_runs_.at(run);
    const auto add = [&served, &code](const std::map<FaultId, int64_t> & frames) {
      for (const auto & [id, captured_at_ns] : frames) {
        if (id.fault_code == code) {
          served.insert(id);
        }
      }
    };
    if (recording_post_fault_.load()) {
      add(recorded_frames_);
    }
    for (const auto & waiting : waiting_recordings_) {
      if (waiting.snapshots.count(run) > 0) {
        add(waiting.frames);
      }
    }
  }
  // Reads the store, so with no lock held. A failure must not keep a recording waiting.
  std::map<FaultId, FreezeFrameRecord> records;
  try {
    for (const auto & id : served) {
      records.emplace(id, make_freeze_frame_record(id));
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Failed to build a freeze-frame record: %s", e.what());
  }

  std::vector<EndedRecording> complete;
  {
    // Held across the writes, so a record cannot land in the bag of a later recording.
    std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
    // False when nothing was captured, or the bag has this frame already.
    const auto is_new = [](std::map<FaultId, int64_t> & frames, const FaultId & id, int64_t captured_at_ns) {
      const auto recorded = frames.find(id);
      if (recorded == frames.end() || captured_at_ns == 0 || captured_at_ns == recorded->second) {
        return false;
      }
      recorded->second = captured_at_ns;
      return true;
    };
    for (const auto & [id, record] : records) {
      if (recording_post_fault_.load() && is_new(recorded_frames_, id, record.captured_at_ns)) {
        write_record(record.message);
      }
    }
    for (auto waiting = waiting_recordings_.begin(); waiting != waiting_recordings_.end();) {
      if (waiting->snapshots.erase(run) == 0) {
        ++waiting;
        continue;
      }
      for (const auto & [id, record] : records) {
        if (is_new(waiting->frames, id, record.captured_at_ns)) {
          write_to_ended(*waiting, record.message);
        }
      }
      if (waiting->snapshots.empty()) {
        complete.push_back(std::move(*waiting));
        waiting = waiting_recordings_.erase(waiting);
      } else {
        ++waiting;
      }
    }
    snapshot_runs_.erase(run);
  }
  for (auto & ended : complete) {
    close_ended_recording(std::move(ended));
  }
}

void RosbagCapture::write_to_ended(EndedRecording & ended, const BufferedMessage & record) {
  try {
    // The confirmation record created the topic.
    auto message = create_bag_message(record.topic, record.timestamp_ns,
                                      record.serialized_data->get_rcl_serialized_message(), node_->get_logger());
    if (!message) {
      return;
    }
    ended.writer->write(message);
    std::lock_guard<std::mutex> plock(pending_mutex_);
    pending_bytes_[ended.recording.bag_path] += record.serialized_data->size();
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Failed to write a %s record to '%s': %s", record.topic.c_str(),
                ended.recording.bag_path.c_str(), e.what());
  }
}

std::set<uint64_t> RosbagCapture::snapshots_running_for_locked(const std::map<FaultId, int64_t> & frames) const {
  std::set<uint64_t> runs;
  if (!config_.wait_for_snapshot) {
    return runs;
  }
  for (const auto & run : snapshot_runs_) {
    const bool serves = std::any_of(frames.begin(), frames.end(), [&run](const auto & frame) {
      return frame.first.fault_code == run.second;
    });
    if (serves) {
      runs.insert(run.first);
    }
  }
  return runs;
}

std::optional<RosbagCapture::EndedRecording> RosbagCapture::hold_for_snapshots_locked(EndedRecording ended) {
  ended.snapshots = snapshots_running_for_locked(ended.frames);
  if (ended.snapshots.empty()) {
    return ended;
  }
  RCLCPP_DEBUG(node_->get_logger(), "Recording '%s' ended and waits for its snapshot",
               ended.recording.bag_path.c_str());
  waiting_recordings_.push_back(std::move(ended));
  if (waiting_recordings_.size() <= kMaxWaitingRecordings) {
    return std::nullopt;
  }
  EndedRecording oldest = std::move(waiting_recordings_.front());
  waiting_recordings_.pop_front();
  RCLCPP_WARN(node_->get_logger(), "More than %zu recordings wait for a snapshot, closing '%s' without its frame",
              kMaxWaitingRecordings, oldest.recording.bag_path.c_str());
  return oldest;
}

void RosbagCapture::close_ended_recording(EndedRecording ended) {
  destroy_writer_under_plugin_lock(ended.writer);
  enqueue_closed_recording(std::move(ended.recording));
}

void RosbagCapture::close_waiting_recordings() {
  std::deque<EndedRecording> waiting;
  {
    std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
    waiting.swap(waiting_recordings_);
  }
  for (auto & ended : waiting) {
    close_ended_recording(std::move(ended));
  }
}

RosbagCapture::FreezeFrameRecord RosbagCapture::make_freeze_frame_record(const FaultId & id) const {
  const std::string & fault_code = id.fault_code;
  const int64_t timestamp_ns = wall_clock_->now_ns();
  nlohmann::json body = {{"fault_code", fault_code}, {"owner", id.owner},
                         {"stamp_ns", timestamp_ns}, {"fault", nullptr},
                         {"freeze_frame", nullptr},  {"freeze_frame_captured_at_ns", nullptr}};
  FreezeFrameRecord record;
  // Each part on its own: a store that fails one read still leaves the other, and
  // the record itself (code + confirm time) is worth writing either way.
  try {
    if (auto fault = storage_->get_fault(id)) {
      body["fault"] = {{"severity", fault->severity},
                       {"description", fault->description},
                       {"status", fault->status},
                       {"first_occurred_ns", fault->first_occurred_ns},
                       {"last_occurred_ns", fault->last_occurred_ns},
                       {"last_passed_ns", fault->last_passed_ns},
                       {"occurrence_count", fault->occurrence_count},
                       {"reporting_sources", fault->reporting_sources}};
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Freeze-frame record for '%s': fault read failed: %s", fault_code.c_str(),
                e.what());
  }
  try {
    if (auto frame = storage_->get_freeze_frame(id)) {
      body["freeze_frame"] = nlohmann::json::parse(frame->data);
      body["freeze_frame_captured_at_ns"] = frame->captured_at_ns;
      record.captured_at_ns = frame->captured_at_ns;
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Freeze-frame record for '%s': freeze-frame read failed: %s", fault_code.c_str(),
                e.what());
  }

  std_msgs::msg::String text;
  text.data = body.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  static const rclcpp::Serialization<std_msgs::msg::String> serializer;
  serializer.serialize_message(&text, serialized.get());

  record.message.topic = kFreezeFrameTopic;
  record.message.message_type = "std_msgs/msg/String";
  record.message.serialized_data = std::move(serialized);
  record.message.timestamp_ns = timestamp_ns;
  return record;
}

BufferedMessage RosbagCapture::make_topology_message(const std::string & fault_code, const char * phase) const {
  const int64_t timestamp_ns = wall_clock_->now_ns();
  auto graph = node_->get_node_graph_interface();
  auto names_of = [](const std::map<std::string, std::vector<std::string>> & by_name) {
    nlohmann::json out = nlohmann::json::array();
    for (const auto & entry : by_name) {
      out.push_back(entry.first);
    }
    return out;
  };
  // null until read: an empty listing would say that every node left. The reads fail when the
  // context is shut down inside the window, for example.
  nlohmann::json nodes = nullptr;
  nlohmann::json topics = nullptr;
  // Each graph read on its own: a node can leave between the listing and the
  // per-node reads, and rcl throws for a node it no longer knows.
  try {
    const auto listed = graph->get_node_names_and_namespaces();
    nodes = nlohmann::json::array();
    for (const auto & [name, ns] : listed) {
      nlohmann::json node = {{"name", ns == "/" ? "/" + name : ns + "/" + name},
                             {"publishers", nullptr},
                             {"subscribers", nullptr},
                             {"services", nullptr}};
      try {
        node["publishers"] = names_of(graph->get_publisher_names_and_types_by_node(name, ns));
        node["subscribers"] = names_of(graph->get_subscriber_names_and_types_by_node(name, ns));
        node["services"] = names_of(graph->get_service_names_and_types_by_node(name, ns));
      } catch (const std::exception &) {
        // Left with what was read before the node went away, null for the rest.
      }
      nodes.push_back(std::move(node));
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Topology record for '%s': node listing failed: %s", fault_code.c_str(), e.what());
  }
  try {
    const auto listed = graph->get_topic_names_and_types();
    topics = nlohmann::json::object();
    for (const auto & [topic, types] : listed) {
      topics[topic] = types;
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Topology record for '%s': topic listing failed: %s", fault_code.c_str(),
                e.what());
  }
  nlohmann::json body = {{"fault_code", fault_code},
                         {"phase", phase},
                         {"stamp_ns", timestamp_ns},
                         {"nodes", std::move(nodes)},
                         {"topics", std::move(topics)}};

  std_msgs::msg::String text;
  text.data = body.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  static const rclcpp::Serialization<std_msgs::msg::String> serializer;
  serializer.serialize_message(&text, serialized.get());

  BufferedMessage msg;
  msg.topic = kTopologyTopic;
  msg.message_type = "std_msgs/msg/String";
  msg.serialized_data = std::move(serialized);
  msg.timestamp_ns = timestamp_ns;
  return msg;
}

namespace {

bool is_secret_parameter(std::string name) {
  std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  for (const char * marker : {"database_url", "password", "passwd", "secret", "token", "credential", "api_key"}) {
    if (name.find(marker) != std::string::npos) {
      return true;
    }
  }
  return false;
}

nlohmann::json parameter_to_json(const rclcpp::ParameterValue & value) {
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL:
      return value.get<bool>();
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return value.get<int64_t>();
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return value.get<double>();
    case rclcpp::ParameterType::PARAMETER_STRING:
      return value.get<std::string>();
    case rclcpp::ParameterType::PARAMETER_BYTE_ARRAY:
      return value.get<std::vector<uint8_t>>();
    case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
      return value.get<std::vector<bool>>();
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
      return value.get<std::vector<int64_t>>();
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
      return value.get<std::vector<double>>();
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      return value.get<std::vector<std::string>>();
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
    default:
      return nullptr;
  }
}

}  // namespace

BufferedMessage RosbagCapture::make_config_message(const std::string & fault_code) const {
  const int64_t timestamp_ns = wall_clock_->now_ns();
  const char * distro = std::getenv("ROS_DISTRO");
  const char * rmw = rmw_get_implementation_identifier();
  nlohmann::json body = {{"fault_code", fault_code},
                         {"stamp_ns", timestamp_ns},
                         {"node", node_->get_fully_qualified_name()},
                         {"versions",
                          {{"ros2_medkit_fault_manager", MEDKIT_FAULT_MANAGER_VERSION},
                           {"ros_distro", distro ? nlohmann::json(distro) : nlohmann::json(nullptr)},
                           {"rmw", rmw ? nlohmann::json(rmw) : nlohmann::json(nullptr)}}},
                         {"rosbag",
                          {{"duration_sec", config_.duration_sec},
                           {"duration_after_sec", config_.duration_after_sec},
                           {"topics", config_.topics},
                           {"include_topics", config_.include_topics},
                           {"exclude_topics", config_.exclude_topics},
                           {"exclude_sensor_topics", config_.exclude_sensor_topics},
                           {"lazy_start", config_.lazy_start},
                           {"format", config_.format},
                           {"max_buffer_mb", config_.max_buffer_mb},
                           {"max_bag_size_mb", config_.max_bag_size_mb},
                           {"max_total_storage_mb", config_.max_total_storage_mb}}},
                         {"parameters", nlohmann::json::object()}};
  try {
    const auto listed = node_->list_parameters({}, rcl_interfaces::srv::ListParameters::Request::DEPTH_RECURSIVE);
    for (const auto & param : node_->get_parameters(listed.names)) {
      // The bag is the file that leaves the robot: a credential (database_url
      // carries the storage password) is named, never written.
      body["parameters"][param.get_name()] = is_secret_parameter(param.get_name())
                                                 ? nlohmann::json("***")
                                                 : parameter_to_json(param.get_parameter_value());
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Config record for '%s': parameter read failed: %s", fault_code.c_str(), e.what());
  }

  std_msgs::msg::String text;
  text.data = body.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  static const rclcpp::Serialization<std_msgs::msg::String> serializer;
  serializer.serialize_message(&text, serialized.get());

  BufferedMessage msg;
  msg.topic = kConfigTopic;
  msg.message_type = "std_msgs/msg/String";
  msg.serialized_data = std::move(serialized);
  msg.timestamp_ns = timestamp_ns;
  return msg;
}

std::deque<BufferedMessage> RosbagCapture::take_reports() {
  std::deque<BufferedMessage> out;
  {
    std::lock_guard<std::mutex> lock(reports_mutex_);
    for (auto & [code, ring] : report_rings_) {
      std::move(ring.reports.begin(), ring.reports.end(), std::back_inserter(out));
    }
    report_rings_.clear();
  }
  std::stable_sort(out.begin(), out.end(), [](const BufferedMessage & a, const BufferedMessage & b) {
    return a.steady_ns < b.steady_ns;
  });
  return out;
}

RosbagCapture::KeepArrivals::KeepArrivals(RosbagCapture & capture) : capture_(capture) {
  std::lock_guard<std::mutex> lock(capture_.buffer_mutex_);
  capture_.keep_arrivals_ = true;
}

RosbagCapture::KeepArrivals::~KeepArrivals() {
  std::lock_guard<std::mutex> lock(capture_.buffer_mutex_);
  capture_.keep_arrivals_ = false;
}

bool RosbagCapture::write_to_open_bag(const std::string & topic, const std::string & msg_type, int64_t timestamp_ns,
                                      const rclcpp::SerializedMessage & msg) {
  if (!active_writer_) {
    return false;
  }
  // Create topic if not already created
  if (created_topics_.find(topic) == created_topics_.end()) {
    rosbag2_storage::TopicMetadata topic_meta;
    topic_meta.name = topic;
    topic_meta.type = msg_type;
    topic_meta.serialization_format = "cdr";
    active_writer_->create_topic(topic_meta);
    created_topics_.insert(topic);
  }

  auto bag_msg = create_bag_message(topic, timestamp_ns, msg.get_rcl_serialized_message(), node_->get_logger());
  if (!bag_msg) {
    return false;
  }
  active_writer_->write(bag_msg);
  recording_bytes_ += msg.size();
  return true;
}

void RosbagCapture::write_buffered(const BufferedMessage & message) {
  // The history a recording claims is sensor history: an older report does not stretch it.
  if (write_to_open_bag(message.topic, message.message_type, message.timestamp_ns, *message.serialized_data) &&
      !is_medkit_record(message.topic) && message.steady_ns < recording_started_at_ns_.load()) {
    recording_started_at_ns_.store(message.steady_ns);
  }
}

bool RosbagCapture::write_record(const BufferedMessage & record) {
  std::lock_guard<std::mutex> wlock(writer_mutex_);
  return write_record_locked(record);
}

bool RosbagCapture::write_record_locked(const BufferedMessage & record) {
  if (!active_writer_) {
    return false;
  }
  try {
    write_to_open_bag(record.topic, record.message_type, record.timestamp_ns, *record.serialized_data);
  } catch (const std::exception & e) {
    rclcpp::Clock clock(*node_->get_clock());
    RCLCPP_WARN_THROTTLE(node_->get_logger(), clock, 1000, "Failed to write a %s record: %s", record.topic.c_str(),
                         e.what());
  }
  return true;
}

void RosbagCapture::write_latched(const BufferedMessage & sample, int64_t timestamp_ns) {
  std::lock_guard<std::mutex> wlock(writer_mutex_);
  try {
    write_to_open_bag(sample.topic, sample.message_type, timestamp_ns, *sample.serialized_data);
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Failed to write the retained message of '%s': %s", sample.topic.c_str(),
                e.what());
  }
}

void RosbagCapture::retain_latched(const BufferedMessage & sample) {
  const auto drop = [this](std::deque<BufferedMessage>::iterator it) {
    latched_bytes_ -= it->serialized_data->size();
    return latched_samples_.erase(it);
  };

  // The other half of max_buffer_mb stays for the ring. A sample larger than this
  // half is not kept: it would push out every other topic and still not fit. What it
  // replaces goes too, or later bags would show an outdated state as the current one.
  const size_t cap_bytes = config_.max_buffer_mb * 1024UL * 1024UL / 2;
  const bool too_large = sample.serialized_data->size() > cap_bytes;

  // Older samples of the topic, newest first. Dropped ones count too, so past the first
  // one that does not fit all older ones go: what is kept has no gaps.
  size_t count = 1;
  size_t bytes = sample.serialized_data->size();
  for (auto it = latched_samples_.end(); it != latched_samples_.begin();) {
    --it;
    if (it->topic != sample.topic) {
      continue;
    }
    ++count;
    bytes += it->serialized_data->size();
    if (too_large || count > kMaxLatchedSamplesPerTopic || bytes > kMaxLatchedBytesPerTopic) {
      it = drop(it);
    }
  }
  if (too_large) {
    return;
  }

  latched_samples_.push_back(sample);
  latched_bytes_ += sample.serialized_data->size();
  while (latched_bytes_ > cap_bytes) {
    drop(latched_samples_.begin());
  }
}

std::vector<BufferedMessage> RosbagCapture::latched_missing_from(const std::deque<BufferedMessage> & messages,
                                                                 const std::set<std::string> & scope) const {
  // The ring holds everything received since its oldest message, and a sample it lost
  // or never had is older than that.
  std::vector<BufferedMessage> missing;
  for (const auto & sample : latched_samples_) {
    if (in_scope(scope, sample.topic) && (messages.empty() || sample.steady_ns < messages.front().steady_ns)) {
      missing.push_back(sample);
    }
  }
  return missing;
}

std::set<std::string> RosbagCapture::capture_filter() const {
  std::lock_guard<std::mutex> lock(capture_topics_mutex_);
  return active_capture_topics_;
}

void RosbagCapture::prune_buffer() {
  // Don't prune during post-fault recording - we need all messages for the final flush
  if (recording_post_fault_.load()) {
    return;
  }

  std::lock_guard<std::mutex> lock(buffer_mutex_);

  if (message_buffer_.empty()) {
    return;
  }

  // Steady clock: a wall-clock step neither empties the buffer nor keeps a message past the window.
  const int64_t duration_ns = static_cast<int64_t>(config_.duration_sec * 1e9);
  const int64_t cutoff_ns = steady_now_ns() - duration_ns;

  while (!keep_arrivals_ && !message_buffer_.empty() && message_buffer_.front().steady_ns < cutoff_ns) {
    buffer_bytes_ -= message_buffer_.front().serialized_data->size();
    message_buffer_.pop_front();
  }

  // RAM cap: drop the oldest messages once the buffer exceeds max_buffer_mb, so a
  // broad subscribe set on a busy robot cannot grow the ring buffer without bound.
  const size_t cap_bytes = config_.max_buffer_mb * 1024UL * 1024UL;
  // A retained sample the ring still holds is the same payload and counts once.
  const auto over_cap = [this, cap_bytes]() {
    if (buffer_bytes_ + latched_bytes_ <= cap_bytes) {
      return false;
    }
    size_t bytes = buffer_bytes_;
    for (const auto & sample : latched_samples_) {
      if (sample.steady_ns >= message_buffer_.front().steady_ns) {
        break;
      }
      bytes += sample.serialized_data->size();
    }
    return bytes > cap_bytes;
  };
  while (message_buffer_.size() > 1 && over_cap()) {
    buffer_bytes_ -= message_buffer_.front().serialized_data->size();
    message_buffer_.pop_front();
  }
}

bool RosbagCapture::is_high_bandwidth_topic(const std::string & topic) {
  // Segment-anchored match (leading '/') so '/camera/image' and '/points' are caught
  // but low-bandwidth lookalikes that merely contain the word - /waypoints,
  // /setpoints, /keypoints, /image_quality on another node - are not.
  static const std::array<const char *, 4> kSegments{"/image", "/points", "/depth", "/compressed"};
  for (const char * seg : kSegments) {
    if (topic.find(seg) != std::string::npos) {
      return true;
    }
  }
  return false;
}

std::map<std::string, std::string> RosbagCapture::resolve_topics() const {
  // Subscribing remaps a name, so a configured name is kept as written. Names read
  // from the graph are not resolved again.
  std::map<std::string, std::string> topics;
  auto add_configured = [this, &topics](const std::string & name) {
    const std::string resolved = resolve_topic_name(*node_, name);
    if (is_medkit_record(resolved) && !reserved_topic_warned_.exchange(true)) {
      RCLCPP_WARN(node_->get_logger(),
                  "Rosbag topic '%s' is not captured: the fault manager writes its own records under that name "
                  "(warned once)",
                  resolved.c_str());
    }
    topics.insert_or_assign(resolved, name);
  };

  if (config_.topics == "config") {
    // Reuse JSON snapshot config topics
    for (const auto & topic : snapshot_config_.default_topics) {
      add_configured(topic);
    }
    for (const auto & [code, topics_vec] : snapshot_config_.fault_specific) {
      for (const auto & topic : topics_vec) {
        add_configured(topic);
      }
    }
    for (const auto & [pattern, topics_vec] : snapshot_config_.patterns) {
      for (const auto & topic : topics_vec) {
        add_configured(topic);
      }
    }
  } else if (config_.topics == "all" || config_.topics == "auto" || config_.topics == "entity") {
    // Broad discovery for the subscribe set ("auto" is an alias for "all"). "entity"
    // also subscribes broadly for pre-roll and narrows to the faulting node's topics
    // only at flush time. Skip gracefully if the context is invalidated mid-call.
    try {
      auto topic_names_and_types = node_->get_topic_names_and_types();
      for (const auto & [topic, types] : topic_names_and_types) {
        // Skip internal ROS topics
        if (topic.find("/parameter_events") != std::string::npos || topic.find("/rosout") != std::string::npos) {
          continue;
        }
        // Skip high-bandwidth sensor topics in broad modes to bound memory
        if (config_.exclude_sensor_topics && is_high_bandwidth_topic(topic)) {
          continue;
        }
        topics.emplace(topic, topic);
      }
    } catch (const std::runtime_error &) {
      // context invalid during shutdown - no topics to add
    }
  } else if (config_.topics == "explicit") {
    // Explicit mode: use only include_topics, no topic derivation
    // Topics will be populated from include_topics below
  } else {
    // Comma-separated list of topics
    std::istringstream iss(config_.topics);
    std::string topic;
    while (std::getline(iss, topic, ',')) {
      // Trim whitespace
      topic.erase(0, topic.find_first_not_of(" \t"));
      topic.erase(topic.find_last_not_of(" \t") + 1);
      if (!topic.empty()) {
        add_configured(topic);
      }
    }
  }

  // Add include_topics
  for (const auto & topic : config_.include_topics) {
    add_configured(topic);
  }

  // Remove exclude_topics
  for (const auto & topic : config_.exclude_topics) {
    topics.erase(resolve_topic_name(*node_, topic));
  }

  // Never a topic named like one of the records, in any mode: `ros2 bag play` of an older recording
  // publishes them, and they would mix with the records of this one.
  for (const char * topic : kRecordTopics) {
    topics.erase(topic);
  }

  return topics;
}

rclcpp::QoS RosbagCapture::resolve_topic_qos(const std::string & topic) const {
  // QoS is resolved once, at subscribe time, from the publishers present then. It is
  // not re-resolved later: if a best-effort publisher appears afterwards on a topic
  // already subscribed as reliable, that publisher is QoS-incompatible and the
  // subscription receives nothing from it. Acceptable for black-box capture, where
  // the publisher set is stable by the time a fault occurs.
  std::vector<rclcpp::TopicEndpointInfo> pubs;
  try {
    pubs = node_->get_publishers_info_by_topic(topic);
  } catch (const std::exception &) {
    return rclcpp::SensorDataQoS();
  }
  if (pubs.empty()) {
    // No known publisher yet - best-effort default. Not upgraded once subscribed,
    // but a topic discovered via get_topic_names_and_types already has a publisher,
    // so this branch is a rare startup race rather than the steady state.
    return rclcpp::SensorDataQoS();
  }

  // Build a subscriber QoS compatible with every publisher while staying as faithful
  // as the offers allow: reliable only if ALL publishers offer reliable, transient-local
  // only if ALL offer it (otherwise the sub would be incompatible and never connect).
  bool all_reliable = true;
  bool all_transient_local = true;
  size_t depth = 10;
  for (const auto & p : pubs) {
    const auto & pq = p.qos_profile();
    if (pq.reliability() != rclcpp::ReliabilityPolicy::Reliable) {
      all_reliable = false;
    }
    if (pq.durability() != rclcpp::DurabilityPolicy::TransientLocal) {
      all_transient_local = false;
    }
    depth = std::max(depth, std::min<size_t>(pq.depth(), 100));
  }

  rclcpp::QoS qos{rclcpp::KeepLast(depth)};
  qos.reliability(all_reliable ? rclcpp::ReliabilityPolicy::Reliable : rclcpp::ReliabilityPolicy::BestEffort);
  qos.durability(all_transient_local ? rclcpp::DurabilityPolicy::TransientLocal : rclcpp::DurabilityPolicy::Volatile);
  return qos;
}

std::set<std::string> RosbagCapture::compute_entity_topics(const FaultId & id) {
  const std::string & fault_code = id.fault_code;
  std::set<std::string> topics;

  // The whole resolution is guarded: this runs on a detached capture thread with
  // no outer catch, and storage_->get_fault() can throw on the sqlite backend
  // (e.g. SQLITE_BUSY). A throw here would terminate the process - the exact crash
  // the crash-safety work removed - so any failure degrades to "write everything".
  try {
    auto fault = storage_->get_fault(id);
    if (fault && !fault->reporting_sources.empty()) {
      // reporting_sources hold the reporting node's FQN (e.g. "/planner_server").
      // Split each into (name, namespace) to match against topic endpoints.
      std::set<std::pair<std::string, std::string>> wanted;
      for (const auto & source : fault->reporting_sources) {
        std::string ns = "/";
        std::string name = source;
        const auto slash = source.rfind('/');
        if (slash != std::string::npos) {
          name = source.substr(slash + 1);
          ns = (slash == 0) ? "/" : source.substr(0, slash);
        }
        if (!name.empty()) {
          wanted.emplace(name, ns);
        }
      }

      // rclcpp does not expose per-node topic listing, so scan each topic's
      // endpoints and keep the topics a wanted node publishes or subscribes to.
      auto owned_by_wanted = [&wanted](const std::vector<rclcpp::TopicEndpointInfo> & eps) {
        for (const auto & ep : eps) {
          if (wanted.count({ep.node_name(), ep.node_namespace()})) {
            return true;
          }
        }
        return false;
      };
      for (const auto & [topic, types] : node_->get_topic_names_and_types()) {
        if (owned_by_wanted(node_->get_publishers_info_by_topic(topic)) ||
            owned_by_wanted(node_->get_subscriptions_info_by_topic(topic))) {
          topics.insert(topic);
        }
      }

      if (!topics.empty()) {
        // Always-on context that makes a scoped bag useful for replay.
        topics.insert("/tf");
        topics.insert("/tf_static");
      }

      // Intersect with the actually-subscribed set so the filter never names a
      // topic that was never buffered (an excluded/sensor topic, or one with no
      // publisher) - which would otherwise be silently absent from the bag.
      const auto subscribed = resolve_topics();
      std::set<std::string> scoped;
      for (const auto & t : topics) {
        if (subscribed.count(t)) {
          scoped.insert(t);
        }
      }
      topics = std::move(scoped);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Entity scope resolution failed for fault '%s' (%s); writing full buffer",
                fault_code.c_str(), e.what());
    topics.clear();
  }

  return topics;
}

void RosbagCapture::resolve_entity_topics(const std::string & fault_code, std::set<std::string> topics) {
  // The topics arrive resolved, for the same reason widen_capture_filter_for() takes
  // them resolved: computing them reads the fault store and walks the ROS graph, and
  // the caller does that once, before it touches any lock.
  if (config_.topics != "entity") {
    topics.clear();
  } else if (!topics.empty()) {
    RCLCPP_INFO(node_->get_logger(), "Entity scope for fault '%s': %zu topic(s) from the faulting node(s) + /tf",
                fault_code.c_str(), topics.size());
  } else {
    RCLCPP_WARN(node_->get_logger(),
                "Entity scope unresolved for fault '%s' (source not a live node, or no buffered topics); "
                "writing the full buffer",
                fault_code.c_str());
  }

  std::lock_guard<std::mutex> lock(capture_topics_mutex_);
  active_capture_topics_ = std::move(topics);
}

bool RosbagCapture::should_capture_topic(const std::string & topic) const {
  std::lock_guard<std::mutex> lock(capture_topics_mutex_);
  // Empty filter = manual modes, or entity resolution found nothing: write everything.
  if (active_capture_topics_.empty()) {
    return true;
  }
  return active_capture_topics_.count(topic) > 0;
}

std::string RosbagCapture::get_topic_type(const std::string & topic) const {
  // node_->get_topic_names_and_types() throws if the rcl context is
  // invalidated mid-call (e.g. SIGINT fires between the check and the rcl
  // call). During shutdown this is expected and not actionable - treat it
  // as "no topic info available right now".
  try {
    auto topic_names_and_types = node_->get_topic_names_and_types();
    auto it = topic_names_and_types.find(topic);
    if (it != topic_names_and_types.end() && !it->second.empty()) {
      return it->second[0];
    }
  } catch (const std::runtime_error &) {
    // context invalid - caller handles empty return
  }
  return "";
}

void RosbagCapture::discard_active_writer(const std::string & bag_path) {
  // Same two-step shape as every other destruction site: out of the member under
  // writer_mutex_, then destroyed under plugin_mutex() with writer_mutex_ already
  // released. Resetting in place under writer_mutex_ - which is how this read
  // before - would take writer_mutex_ then plugin_mutex(), the reverse of
  // open_bag_writer(), and close a deadlock cycle.
  std::unique_ptr<rosbag2_cpp::Writer> closing_writer;
  {
    std::lock_guard<std::mutex> wlock(writer_mutex_);
    closing_writer = std::move(active_writer_);
    created_topics_.clear();
  }
  destroy_writer_under_plugin_lock(closing_writer);

  std::error_code ec;
  std::filesystem::remove_all(bag_path, ec);
}

std::optional<std::string> RosbagCapture::open_bag_writer(const std::string & fault_code) {
  // Built first: it reads the node's parameters, which must not happen under the
  // plugin lock or writer_mutex_ taken below.
  const auto config_record = make_config_message(fault_code);
  auto claimed = generate_bag_path(fault_code);
  if (!claimed) {
    RCLCPP_ERROR(node_->get_logger(), "No free bag path for fault '%s'", fault_code.c_str());
    return std::nullopt;
  }
  std::string bag_path = std::move(*claimed);

  try {
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = bag_path;
    storage_options.storage_id = config_.format;
    storage_options.max_bagfile_size = config_.max_bag_size_mb * 1024 * 1024;

    // Construct AND open under plugin_mutex(): open() is the call that loads the
    // storage plugin, so a close running concurrently anywhere in the process is
    // what has to be excluded. The constructor is in the same critical section
    // because a Writer that fails to open is destroyed on the way out of this
    // scope - the local is declared after the guard, so unwinding destroys it
    // first and the failed writer's destructor is still covered.
    std::lock_guard<std::mutex> plock(plugin_mutex());
    auto writer = std::make_unique<rosbag2_cpp::Writer>();
    writer->open(storage_options);
    // The directory exists now and keeps the name by itself.
    release_bag_path_claim(bag_path);

    // Published into the member only once it is open, under writer_mutex_ and
    // nested inside plugin_mutex(). This is the one place the two are held
    // together, and this is the direction every other path must agree with:
    // plugin_mutex() -> writer_mutex_, never the reverse. Taking writer_mutex_
    // here rather than around open() also keeps message_callback off the open
    // I/O it used to wait behind.
    std::lock_guard<std::mutex> wlock(writer_mutex_);
    active_writer_ = std::move(writer);
    created_topics_.clear();
    recording_bytes_.store(0);
    // Once per recording: every path that opens one comes through here.
    write_record_locked(config_record);
    return bag_path;

  } catch (const std::exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open bag file '%s': %s", bag_path.c_str(), e.what());
    // Both guards above are gone by the time this runs (unwinding destroyed
    // them), so discard_active_writer() is free to take them again in its own
    // order. active_writer_ is untouched by a failed open - the writer only
    // reaches the member once open() has returned - so this is here for the
    // partial directory on disk. The path was free when it was claimed, so
    // whatever is there now is this capture's.
    discard_active_writer(bag_path);
    release_bag_path_claim(bag_path);
    return std::nullopt;
  }
}

void RosbagCapture::restore_buffer(std::deque<BufferedMessage> messages) {
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    for (const auto & message : messages) {
      buffer_bytes_ += message.serialized_data->size();
    }
    messages.insert(messages.end(), std::make_move_iterator(message_buffer_.begin()),
                    std::make_move_iterator(message_buffer_.end()));
    message_buffer_ = std::move(messages);
  }
  prune_buffer();
}

bool RosbagCapture::quota_admits_recording(const FaultId & id, const std::set<std::string> & entity_topics) {
  // Only what the flush writes: the entity topics when resolved, else the whole buffer.
  size_t buffered_bytes = 0;
  size_t latched_bytes = 0;
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    for (const auto & sample : latched_missing_from(message_buffer_, entity_topics)) {
      latched_bytes += sample.serialized_data->size();
    }
    if (entity_topics.empty()) {
      buffered_bytes = buffer_bytes_;
    } else {
      for (const auto & message : message_buffer_) {
        if (entity_topics.count(message.topic) > 0) {
          buffered_bytes += message.serialized_data->size();
        }
      }
    }
  }
  // Recordings closed but not stored yet: the retention counts those it does not hold yet.
  std::vector<std::pair<std::string, size_t>> pending;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending.assign(pending_bytes_.begin(), pending_bytes_.end());
  }
  const double window = config_.duration_sec > 0.0 ? config_.duration_after_sec / config_.duration_sec : 0.0;
  const auto reserve =
      latched_bytes + static_cast<size_t>(static_cast<double>(buffered_bytes) * (1.0 + std::max(0.0, window)));
  return retention_->admits_new_recording(id, reserve, pending);
}

RosbagCapture::FlushResult RosbagCapture::flush_to_bag(const std::string & fault_code) {
  // Snapshot the entity filter once (empty = write everything) so the flush loop
  // does not take capture_topics_mutex_ for every buffered message.
  const std::set<std::string> filter = capture_filter();

  // Copy buffer under lock, then release to avoid holding mutex during IO
  std::deque<BufferedMessage> messages_to_write;
  std::vector<BufferedMessage> latched;
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    if (message_buffer_.empty()) {
      // Not a failure. Right after a post-fault window closes the buffer is empty
      // by construction, and the caller can still serve the fault with a
      // post-fault-only recording - so the distinction from an I/O error matters.
      // Held raw reports do not count as history here: they are context, and the
      // post-fault-only recording writes them itself.
      return {FlushStatus::kEmptyBuffer, ""};
    }
    latched = latched_missing_from(message_buffer_, filter);
    messages_to_write = std::move(message_buffer_);
    message_buffer_.clear();
    buffer_bytes_ = 0;
  }

  // Before the open, so what arrives during it is not older than this.
  const int64_t taken_at_ns = wall_clock_->now_ns();
  auto opened = open_bag_writer(fault_code);
  if (!opened) {
    // The next fault within duration_sec needs this history. The raw reports stay
    // in their rings: in message_buffer_ they would count toward max_buffer_mb and
    // prune_buffer() could drop them for sensor data.
    restore_buffer(std::move(messages_to_write));
    return {FlushStatus::kIoError, ""};
  }
  const std::string bag_path = *opened;

  // The raw reports of the window go in as well, merged in time order so the bag
  // reads as one timeline. Taken only once the bag is open (see above).
  messages_to_write = merge_by_time(std::move(messages_to_write), take_reports());

  try {
    // write_buffered() moves the start back to the steady receipt time of the oldest
    // written message, so a buffer that never filled or an entity filter that matched
    // nothing claims no history it lacks, and a wall-clock step cannot move the start.
    recording_started_at_ns_.store(steady_now_ns());

    // Stamped just before the history, not with the time they arrived: that can be
    // hours ago, and a player would wait through the gap.
    const int64_t opened_at_ns = just_before(messages_to_write, filter, taken_at_ns);
    for (const auto & sample : latched) {
      write_latched(sample, opened_at_ns);
    }

    // Write messages (no buffer_mutex_ held, writer_mutex_ only for brief access)
    size_t msg_count = 0;
    for (const auto & msg : messages_to_write) {
      if (in_scope(filter, msg.topic)) {
        std::lock_guard<std::mutex> wlock(writer_mutex_);
        write_buffered(msg);
        ++msg_count;
      }
    }

    RCLCPP_DEBUG(node_->get_logger(), "Flushed %zu messages to bag: %s", msg_count, bag_path.c_str());

    // Note: Writer is NOT closed here - it stays open for post-fault recording
    // It will be closed in post_fault_timer_callback()

    return {FlushStatus::kOk, bag_path};

  } catch (const std::exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to write bag file '%s': %s", bag_path.c_str(), e.what());
    discard_active_writer(bag_path);
    return {FlushStatus::kIoError, ""};
  }
}

void RosbagCapture::write_latched_to_empty_bag() {
  const std::set<std::string> filter = capture_filter();
  int64_t timestamp_ns = wall_clock_->now_ns();
  std::vector<BufferedMessage> latched;
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    latched = latched_missing_from(message_buffer_, filter);
    // Received while the bag was opened: the retained samples come before it.
    timestamp_ns = std::min(timestamp_ns, just_before(message_buffer_, filter, timestamp_ns));
  }
  for (const auto & sample : latched) {
    write_latched(sample, timestamp_ns);
  }
}

void RosbagCapture::write_arrived_messages(bool then_write_directly) {
  const std::set<std::string> filter = capture_filter();
  // Held from before the switch until the last buffered message is written, so a
  // message written directly waits for the older ones and the bag stays in order.
  std::lock_guard<std::mutex> wlock(writer_mutex_);
  std::deque<BufferedMessage> arrived;
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    arrived.swap(message_buffer_);
    buffer_bytes_ = 0;
    if (then_write_directly) {
      recording_post_fault_.store(true);
    }
  }
  // After the switch, so a report is either in here or goes to the bag itself (see hold_report()).
  arrived = merge_by_time(std::move(arrived), take_reports());
  for (const auto & message : arrived) {
    if (!in_scope(filter, message.topic)) {
      continue;
    }
    // One failed write costs one message, as in the post-fault window.
    try {
      write_buffered(message);
    } catch (const std::exception & e) {
      rclcpp::Clock clock(*node_->get_clock());
      RCLCPP_WARN_THROTTLE(node_->get_logger(), clock, 1000, "Failed to write a message received during the flush: %s",
                           e.what());
    }
  }
}

namespace {

/// 64-bit FNV-1a of @p text as 16 lowercase hex digits. Used only to keep two
/// truncated bag directory names apart, never to identify a fault, so a
/// non-cryptographic digest is the right tool for it.
std::string fnv1a_hex(const std::string & text) {
  uint64_t hash = 14695981039346656037ULL;
  for (const char character : text) {
    // `char` is signed here, so widen through `unsigned char` to hash the byte
    // value rather than a sign-extended one.
    hash ^= static_cast<uint64_t>(static_cast<unsigned char>(character));
    hash *= 1099511628211ULL;
  }
  std::ostringstream oss;
  oss << std::hex << std::setw(16) << std::setfill('0') << hash;
  return oss.str();
}

}  // namespace

std::string RosbagCapture::bag_directory_name(const std::string & fault_code, int64_t timestamp_ms) {
  // One path component may be 255 bytes. rosbag2's storage plugins write the
  // data file inside the directory as "<component>_<n>.<ext>", where the
  // extension is the one the plugin produces - ".db3" or ".mcap"; "sqlite3" is
  // a storage id, not a suffix, and no file is ever named that. The longest
  // that reaches in practice is "_999.mcap", 9 bytes.
  //
  // That 9 is worst-case for *our* configuration, not for rosbag2 in general:
  // `storage_preset_profile` is left unset (see the StorageOptions built in
  // `flush_to_bag`), so sqlite3 runs journal_mode=MEMORY and writes no
  // sidecars. Under rosbag2's `resilient` preset the WAL sidecar would make it
  // "_999.db3-wal", 12 bytes - which is exactly the reserve and no more. So 12
  // is headroom against a wider split index today, and the margin that keeps a
  // preset change from silently overrunning tomorrow.
  constexpr size_t kNameMax = 255;
  constexpr size_t kWriterSuffixBudget = 12;
  // 16 hex digits of digest plus the '_' separating them from the kept prefix.
  constexpr size_t kDigestFieldWidth = 17;

  const std::string prefix = "fault_";
  const std::string suffix = "_" + std::to_string(timestamp_ms);
  const size_t fixed = prefix.size() + suffix.size() + kWriterSuffixBudget;
  const size_t code_budget = kNameMax > fixed ? kNameMax - fixed : 0;

  if (fault_code.size() <= code_budget) {
    return prefix + fault_code + suffix;
  }

  // Truncating on its own would let two distinct codes sharing a long prefix
  // name one directory, and nothing downstream would reject that:
  // `rosbag_files.file_path` carries no UNIQUE constraint, and two rows
  // pointing at one bag is a supported state rather than an error - it is how
  // a burst of correlated faults shares a recording, which is what
  // `path_shared_with_other_fault` exists to protect. So the collision would
  // be written rather than refused, and the losing writer's failure is caught
  // and logged inside `flush_to_bag` - the same silent loss this bound was
  // added to remove. A digest of the whole code separates them: 64-bit FNV-1a
  // is collision-resistant rather than collision-free, so this bounds the risk
  // at roughly 2^-64 per pair rather than eliminating it outright.
  const size_t kept = code_budget > kDigestFieldWidth ? code_budget - kDigestFieldWidth : 0;
  return prefix + fault_code.substr(0, kept) + "_" + fnv1a_hex(fault_code) + suffix;
}

std::optional<std::string> RosbagCapture::claim_bag_path(const std::string & base_path, const std::string & fault_code,
                                                         int64_t timestamp_ms) {
  std::error_code ec;
  std::filesystem::create_directories(base_path, ec);
  if (ec) {
    return std::nullopt;
  }
  constexpr int kMaxAttempts = 1000;
  for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
    std::string candidate = base_path + "/" + bag_directory_name(fault_code, timestamp_ms + attempt);
    // create_directory is atomic: of two captures racing for one name, one gets the claim.
    if (!std::filesystem::create_directory(candidate + kBagPathClaimSuffix, ec) || ec) {
      ec.clear();
      continue;
    }
    if (!std::filesystem::exists(candidate, ec)) {
      return candidate;
    }
    release_bag_path_claim(candidate);
  }
  return std::nullopt;
}

void RosbagCapture::release_bag_path_claim(const std::string & bag_path) {
  std::error_code ec;
  std::filesystem::remove(bag_path + kBagPathClaimSuffix, ec);
}

std::optional<std::string> RosbagCapture::generate_bag_path(const std::string & fault_code) const {
  std::string base_path;

  if (config_.storage_path.empty()) {
    // Use system temp directory
    base_path = std::filesystem::temp_directory_path().string();
  } else {
    base_path = config_.storage_path;
  }

  const int64_t timestamp = wall_clock_->now_ns() / 1'000'000;

  return claim_bag_path(base_path, fault_code, timestamp);
}

// Directory total: what the recording costs against max_total_storage_mb and what eviction frees.
// The API reports the named storage files instead, see core::rosbag_served_bytes().
size_t RosbagCapture::calculate_bag_size(const std::string & bag_path) const {
  size_t total_size = 0;

  try {
    if (std::filesystem::is_directory(bag_path)) {
      for (const auto & entry : std::filesystem::recursive_directory_iterator(bag_path)) {
        if (entry.is_regular_file()) {
          total_size += entry.file_size();
        }
      }
    } else if (std::filesystem::is_regular_file(bag_path)) {
      total_size = std::filesystem::file_size(bag_path);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Failed to calculate bag size for '%s': %s", bag_path.c_str(), e.what());
  }

  return total_size;
}

void RosbagCapture::write_manifest(const std::string & bag_path, int64_t created_at_ns) {
  try {
    if (const auto error = core::write_recording_manifest(bag_path, created_at_ns)) {
      RCLCPP_WARN(node_->get_logger(), "No manifest written for recording '%s': %s", bag_path.c_str(), error->c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "No manifest written for recording '%s': %s", bag_path.c_str(), e.what());
  }
}

bool RosbagCapture::store_rows_or_discard_bag(std::vector<RosbagFileInfo> rows, const std::string & bag_path,
                                              const core::DeleteGenerations & joined) {
  // Every row of one recording carries its created_at_ns.
  const int64_t created_at_ns = rows.empty() ? 0 : rows.front().created_at_ns;
  auto outcome = retention_->store(std::move(rows), joined);
  // On this thread, with the retention mutex released, and before the caller logs the stored bag.
  for (const auto & recording : outcome.unlink_paths) {
    retention_worker_->remove_recording(recording);
  }

  if (outcome.result == core::StoreResult::kAllFaultsCleared) {
    // Every fault of the recording was cleared before its row was stored; nothing
    // references the bag, so it goes the way auto-cleanup would have taken it.
    std::error_code ec;
    std::filesystem::remove_all(bag_path, ec);
    RCLCPP_INFO(node_->get_logger(), "Bag file discarded (all its faults cleared before it was stored): %s",
                bag_path.c_str());
    return false;
  }

  if (outcome.result == core::StoreResult::kDroppedOverQuota) {
    const char * reason = outcome.drop_reason == core::StoreOutcome::DropReason::kDegradedQuota
                              ? "the retention configuration is invalid, so the quota is a hard stop"
                              : "over_quota is drop";
    std::error_code ec;
    std::filesystem::remove_all(bag_path, ec);
    if (ec) {
      RCLCPP_WARN(node_->get_logger(),
                  "Recording '%s' (%zu bytes) does not fit snapshots.rosbag.max_total_storage_mb (%zu bytes): %s. "
                  "It could not be removed (%s); the directory stays, unreachable and uncounted",
                  bag_path.c_str(), outcome.recording_bytes, outcome.limit_bytes, reason, ec.message().c_str());
    } else {
      RCLCPP_WARN(node_->get_logger(),
                  "Recording '%s' (%zu bytes) dropped, it does not fit snapshots.rosbag.max_total_storage_mb "
                  "(%zu bytes): %s",
                  bag_path.c_str(), outcome.recording_bytes, outcome.limit_bytes, reason);
    }
    return false;
  }

  if (outcome.result == core::StoreResult::kInDoubt) {
    // The row may be committed: removing the directory could lose a stored recording.
    RCLCPP_WARN(node_->get_logger(),
                "Recording '%s' kept: the commit outcome of its rosbag metadata is unknown (%s). If its row was not "
                "stored, the directory is not listed and not counted against the quota",
                bag_path.c_str(), outcome.error.c_str());
    return false;
  }

  if (outcome.result == core::StoreResult::kStoreFailed) {
    // Without a row nothing can ever reach this bag: retrieval is keyed by fault
    // code, and quota accounting enumerates rows, so a kept directory would sit
    // on disk unreachable and uncounted, and the next full storage would not even
    // be able to evict it.
    std::error_code ec;
    std::filesystem::remove_all(bag_path, ec);
    if (ec) {
      // Say so rather than claim a discard that did not happen: what is left is the
      // unreachable, uncounted directory the discard exists to prevent.
      RCLCPP_WARN(node_->get_logger(),
                  "Failed to store rosbag metadata for '%s' (%s), and the bag could not be removed either (%s); "
                  "it is now unreachable and uncounted on disk",
                  bag_path.c_str(), outcome.error.c_str(), ec.message().c_str());
    } else {
      RCLCPP_WARN(node_->get_logger(),
                  "Failed to store rosbag metadata for '%s' (%s); discarded the bag, nothing could reference it",
                  bag_path.c_str(), outcome.error.c_str());
    }
    return false;
  }

  // A failed quota leaves the rows stored, so the bag stays: the retention has logged it. A store whose cap
  // removed every new row kept nothing, and has no pass of its own.
  if (outcome.new_rows_stored) {
    post_floor_pass(rosbag_recording_id(bag_path), created_at_ns);
  }
  return true;
}

uint64_t RosbagCapture::floor_bytes() const {
  const auto state = retention_->policy_state();
  return state->policy ? mib_to_bytes(static_cast<uint64_t>(state->policy->min_free_disk_mb())) : uint64_t{0};
}

void RosbagCapture::post_floor_pass(const std::string & recording_id, int64_t created_at_ns) {
  if (floor_bytes() == 0) {
    return;
  }
  // The worker is drained before this capture is destroyed (see the constructor).
  retention_worker_->post("floor", [this, recording_id, created_at_ns]() {
    run_floor_pass(recording_id, created_at_ns);
  });
}

bool RosbagCapture::floor_admits_recording(const FaultId & id) {
  const std::string & fault_code = id.fault_code;
  const uint64_t floor = floor_bytes();
  if (floor == 0) {
    return true;
  }
  const auto space = measure_free_space();
  if (!space || space->available >= floor) {
    return true;
  }
  core::SpaceScope unreclaimable;
  try {
    list_unreclaimable(unreclaimable);
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(),
                "Could not read the storage for the min_free_disk_mb check of fault '%s'; recording it: %s",
                fault_code.c_str(), e.what());
    return true;
  } catch (...) {
    RCLCPP_WARN(node_->get_logger(),
                "Could not read the storage for the min_free_disk_mb check of fault '%s'; recording it: unknown "
                "exception",
                fault_code.c_str());
    return true;
  }
  if (retention_->has_space_candidate_for_fault(id, unreclaimable.other_device_paths, unreclaimable.unremovable_paths,
                                                unreclaimable.missing_paths)) {
    return true;
  }
  RCLCPP_INFO(node_->get_logger(),
              "Not recording fault '%s': the free space under the storage path is %llu bytes, below "
              "snapshots.rosbag.retention.min_free_disk_mb (%llu bytes), and no recording of its priority or lower "
              "on that file system can be deleted; the buffered history stays for the next fault",
              fault_code.c_str(), static_cast<unsigned long long>(space->available),
              static_cast<unsigned long long>(floor));
  return false;
}

void RosbagCapture::list_unreclaimable(core::SpaceScope & scope) const {
  std::error_code ec;
  const auto measured = nearest_existing(storage_root(config_.storage_path, ec), ec);
  struct stat measured_stat {};
  const bool measured_known = !ec && ::stat(measured.c_str(), &measured_stat) == 0;
  for (const auto & row : storage_->get_all_rosbag_files()) {
    // lstat: a removal deletes the entry itself, not the target of a link.
    struct stat recording {};
    if (::lstat(row.file_path.c_str(), &recording) != 0) {
      // After another error (EACCES, ELOOP, EIO) the directory may exist: its rows stay.
      if (errno == ENOENT || errno == ENOTDIR) {
        scope.missing_paths.insert(row.file_path);
      } else {
        scope.unremovable_paths.insert(row.file_path);
      }
      continue;
    }
    if (measured_known && recording.st_dev != measured_stat.st_dev) {
      scope.other_device_paths.insert(row.file_path);
      continue;
    }
    // remove_all() empties the directory, then unlinks it from its parent.
    const auto parent = std::filesystem::path(row.file_path).parent_path();
    if ((S_ISDIR(recording.st_mode) && ::access(row.file_path.c_str(), W_OK | X_OK) != 0) ||
        ::access(parent.c_str(), W_OK | X_OK) != 0) {
      scope.unremovable_paths.insert(row.file_path);
    }
  }
}

std::optional<RosbagCapture::FreeSpace> RosbagCapture::measure_free_space() const {
  std::error_code ec;
  std::filesystem::path path = storage_root(config_.storage_path, ec);
  if (!ec && !capacity_file_.empty()) {
    std::string error;
    const auto free_bytes = test_capacity_free_bytes(capacity_file_, path, error);
    if (!free_bytes) {
      RCLCPP_WARN(node_->get_logger(),
                  "Could not compute the free space from %s (%s): %s; this min_free_disk_mb check is skipped",
                  capacity_file_.c_str(), kTestCapacityEnv, error.c_str());
      return std::nullopt;
    }
    return FreeSpace{static_cast<uint64_t>(std::max<int64_t>(*free_bytes, 0)), *free_bytes};
  }
  path = nearest_existing(path, ec);
  std::filesystem::space_info space{};
  if (!ec) {
    space = std::filesystem::space(path, ec);
  }
  if (ec) {
    RCLCPP_WARN(node_->get_logger(),
                "Could not read the free space under the rosbag storage path ('%s'): %s; this min_free_disk_mb check "
                "is skipped",
                path.string().c_str(), ec.message().c_str());
    return std::nullopt;
  }
  return FreeSpace{static_cast<uint64_t>(space.available), saturated_int64(static_cast<uint64_t>(space.free))};
}

bool RosbagCapture::run_floor_pass(const std::string & new_recording_id, int64_t new_created_at_ns) {
  uint64_t floor = floor_bytes();
  if (floor == 0) {
    return true;
  }
  // Measured after each removal, never estimated: the listed size of a recording is not what deleting it frees.
  size_t removed = 0;
  bool exhausted = false;
  bool storage_failed = false;
  core::SpaceScope scope;
  scope.own_recording_id = new_recording_id;
  scope.own_created_at_ns = new_created_at_ns;
  auto space = measure_free_space();
  // Read at each step: a runtime change of min_free_disk_mb applies to the next step of this pass.
  const auto below_floor = [this, &floor, &space]() {
    floor = floor_bytes();
    return space && space->available < floor;
  };
  if (below_floor()) {
    // Once per pass: a recording stored during the pass is written under the storage path.
    try {
      list_unreclaimable(scope);
    } catch (const std::exception & e) {
      storage_failed = true;
      RCLCPP_WARN(node_->get_logger(),
                  "Rosbag free-space pass could not read the storage; nothing is removed until the next pass: %s",
                  e.what());
    } catch (...) {
      storage_failed = true;
      RCLCPP_WARN(node_->get_logger(),
                  "Rosbag free-space pass could not read the storage; nothing is removed until the next pass: "
                  "unknown exception");
    }
  }
  while (!storage_failed && below_floor()) {
    const auto step = retention_->evict_one_for_space(scope);
    if (step.result == core::SpaceStep::Result::kFailed) {
      storage_failed = true;
      break;  // the step logged its WARN
    }
    if (step.result == core::SpaceStep::Result::kNoCandidate) {
      exhausted = true;
      break;
    }
    if (step.result == core::SpaceStep::Result::kOwnGone) {
      RCLCPP_DEBUG(node_->get_logger(), "Rosbag free-space pass ended: no row names recording '%s' any more",
                   new_recording_id.c_str());
      break;
    }
    ++removed;
    const auto & freed = step.recording;
    const bool gone = freed && scope.missing_paths.count(freed->path) != 0;
    bool unlinked = true;
    if (freed && freed->recording_id != new_recording_id) {
      unlinked = retention_worker_->remove_recording(*freed);
    } else if (freed) {
      // The new recording itself: nothing of the same or a lower priority was left.
      const size_t bytes = calculate_bag_size(freed->path);
      std::error_code ec;
      std::filesystem::remove_all(freed->path, ec);
      if (ec) {
        unlinked = false;
        RCLCPP_WARN(node_->get_logger(),
                    "Recording '%s' (%zu bytes) does not fit snapshots.rosbag.retention.min_free_disk_mb (%llu "
                    "bytes free, the floor is %llu bytes). It could not be removed (%s); the directory stays, "
                    "unreachable and uncounted",
                    freed->path.c_str(), bytes, static_cast<unsigned long long>(space->available),
                    static_cast<unsigned long long>(floor), ec.message().c_str());
      } else {
        RCLCPP_WARN(node_->get_logger(),
                    "Recording '%s' (%zu bytes) dropped, it does not fit snapshots.rosbag.retention.min_free_disk_mb "
                    "(%llu bytes free, the floor is %llu bytes): no recording of the same or a lower priority is left",
                    freed->path.c_str(), bytes, static_cast<unsigned long long>(space->available),
                    static_cast<unsigned long long>(floor));
      }
    }
    // The failed removal logged its WARN, and its rows are gone. The pass ends, so no other row goes.
    if (!unlinked) {
      break;
    }
    // Its directory did not exist before the pass: the removal freed nothing to measure.
    if (gone) {
      continue;
    }
    const int64_t before = space->free;
    space = measure_free_space();
    // Space freed late (btrfs, ZFS) or held by an open file does not show yet: the next pass carries on.
    // free, not available: below the root reserve available stays 0 while a removal frees blocks.
    if (space && space->free <= before) {
      RCLCPP_INFO(node_->get_logger(),
                  "Rosbag free-space pass ended below snapshots.rosbag.retention.min_free_disk_mb (%llu bytes) with "
                  "%llu bytes free: the measured free space did not go up after removing a recording; the next "
                  "pass carries on",
                  static_cast<unsigned long long>(floor), static_cast<unsigned long long>(space->available));
      break;
    }
  }
  const bool met = space && space->available >= floor;
  if (met) {
    exhausted_logged_ = false;
  }
  if (exhausted && !exhausted_logged_) {
    exhausted_logged_ = true;
    RCLCPP_WARN(node_->get_logger(),
                "Rosbag free-space pass stopped below snapshots.rosbag.retention.min_free_disk_mb (%llu bytes) with "
                "%llu bytes free: no recording that this pass may delete is left",
                static_cast<unsigned long long>(floor), static_cast<unsigned long long>(space->available));
  }
  const std::string free_text = space ? std::to_string(space->available) : "unknown";
  RCLCPP_DEBUG(node_->get_logger(), "floor pass: removed=%zu free=%s floor=%llu met=%s source=%s", removed,
               free_text.c_str(), static_cast<unsigned long long>(floor), met ? "true" : "false",
               capacity_file_.empty() ? "filesystem" : "test-capacity");
  return !storage_failed && space.has_value();
}

void RosbagCapture::arm_post_fault_timer() {
  // Re-arm rather than replace. rcl_timer_reset() restarts the period from now and
  // clears the cancelled flag, so one timer serves every recording and no timer is
  // ever destroyed while another is being created. See the header for why the
  // destruction side could not simply be locked instead.
  if (post_fault_timer_) {
    post_fault_timer_->reset();
    return;
  }

  // The one creation this class performs for this timer, serialised against the
  // other node-mutating calls (the discovery timer, the capture subscriptions).
  const auto period =
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(config_.duration_after_sec));
  std::lock_guard<std::mutex> lock(node_ops_mutex_);
  post_fault_timer_ = node_->create_wall_timer(period, [this]() {
    post_fault_timer_callback();
  });
}

void RosbagCapture::post_fault_timer_callback() {
  finalize_post_fault_recording();
}

void RosbagCapture::finalize_post_fault_recording() {
  // Cancel timer (one-shot) and stop post-fault recording (no more direct writes
  // to bag). Clearing the guard under the lock is what makes the attach decision
  // race-free: a confirmation from now on opens its own bag rather than joining
  // a recording that is already being finalised. Testing the guard under the same
  // lock also settles a timer firing concurrently with stop() - the loser sees the
  // recording already claimed and returns.
  EndedRecording ended;
  std::string & bag_path = ended.recording.bag_path;
  int64_t started_at_ns = 0;
  std::optional<EndedRecording> to_close;
  // The window-end graph snapshot, built before the lock: enumerating the graph
  // under post_fault_timer_mutex_ would hold off every confirmation meanwhile.
  // Written below only if the recording it was built for is still the one being
  // closed: stop() and the timer can both get here, and the loser may find the
  // next recording in place by the time it takes the lock.
  std::optional<BufferedMessage> window_end_topology;
  std::string topology_bag_path;
  if (recording_post_fault_.load()) {
    std::string code;
    {
      std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
      code = current_fault_id_.fault_code;
      topology_bag_path = current_bag_path_;
    }
    window_end_topology = make_topology_message(code, "window_end");
  }
  {
    std::lock_guard<std::mutex> lock(post_fault_timer_mutex_);
    if (!recording_post_fault_.load()) {
      return;
    }
    if (post_fault_timer_) {
      // Cancelled, not released: the timer outlives the recording and is re-armed
      // by the next one. See arm_post_fault_timer().
      post_fault_timer_->cancel();
    }
    recording_post_fault_.store(false);
    ended.recording.attached_ids.swap(attached_fault_ids_);
    ended.frames.swap(recorded_frames_);
    ended.recording.delete_generations.swap(recording_generations_);
    std::swap(ended.recording.fault_id, current_fault_id_);
    bag_path.swap(current_bag_path_);
    // Taken here, under the lock that clears the guard: a confirmation racing this
    // finalise opens its own recording the moment the guard drops, and would
    // otherwise overwrite the start time before this bag's row is built.
    started_at_ns = recording_started_at_ns_.exchange(0);
    {
      // The writer has to change hands under that same lock. Clearing the guard is
      // precisely what invites a boundary confirmation in, and it opens ITS writer
      // into active_writer_; if this finalise were still to reach for writer_mutex_
      // afterwards it would destroy that writer, leaving the new recording to write
      // through a null pointer - every message silently dropped - and still store a
      // row for the empty bag it produced. Which is #574 again, now as a race and
      // with a row that lies about it.
      std::lock_guard<std::mutex> wlock(writer_mutex_);
      // Last message of the window, written while the writer is still this
      // recording's and before the guard lets the next one in.
      if (window_end_topology && topology_bag_path == bag_path) {
        write_record_locked(*window_end_topology);
      }
      ended.writer = std::move(active_writer_);
      created_topics_.clear();
      {
        // Taken after the last write, which needs this lock, and registered under the lock that
        // cleared the guard: a confirmation that sees the guard down also sees this recording.
        std::lock_guard<std::mutex> plock(pending_mutex_);
        pending_bytes_[bag_path] = recording_bytes_.exchange(0);
      }
      // Measured here, with the writer already out of reach of message_callback, and
      // not further down: closing the bag flushes it and writes metadata.yaml, and
      // the size walk recurses the directory. Both are the fault manager's own time
      // on whatever the storage happens to be, and neither adds a message to the
      // bag. Charging them to the recording would inflate a stored duration_sec
      // without bound on slow storage.
      ended.recording.duration_sec = span_sec_since(started_at_ns);
    }
    {
      // The entity filter belongs to the recording being handed over, so it is
      // dropped here rather than at the end of this function. Cleared after the
      // lock it would land on the NEXT recording, which resolves its own scope the
      // moment the guard drops, and an empty filter means "write everything" - the
      // boundary bag would quietly become a whole-graph capture, in "entity", which
      // is the default mode.
      //
      // AFTER the writer has been taken, not before. A callback that already read
      // the guard as true is between should_capture_topic() and writer_mutex_; if
      // the filter emptied while it sat there, it would take the empty set for
      // "write everything" and append an out-of-scope topic to the bag now being
      // closed. Past this point active_writer_ is null, so such a callback writes
      // nowhere. No new recording can install its own filter in between either -
      // post_fault_timer_mutex_ is still held, and a confirmation has to pass it.
      std::lock_guard<std::mutex> tlock(capture_topics_mutex_);
      active_capture_topics_.clear();
    }
    // The end of the window, not of the wait below: recordings are ordered by it.
    ended.recording.created_at_ns = wall_clock_->now_ns();
    // Under the lock that ended the recording, or a snapshot could finish in between.
    to_close = hold_for_snapshots_locked(std::move(ended));
  }
  if (!to_close) {
    return;
  }

  // Closed outside all three of post_fault_timer_mutex_, capture_topics_mutex_ and
  // writer_mutex_: flushing the bag and writing metadata.yaml is real I/O, and the
  // writer is exclusively ours now (taken out above), so nothing is gained by
  // holding the post-roll state or the write path hostage while it finishes. That
  // reasoning was the original author's and it still holds - writer_mutex_ in
  // particular is taken by message_callback for every post-fault message, and a
  // close charged to it stalls the next recording's write path, not just its open.
  //
  // What it does NOT buy is safety, which is what plugin_mutex() is for: ~Writer
  // can unload the storage plugin's shared library while another Writer for the
  // same format is loading it, anywhere in the process, and that double unload
  // segfaults in rcutils_unload_shared_library. The close is therefore charged to
  // the plugin lock and to nothing else, and a concurrent open_bag_writer() waits
  // behind it. It must also close BEFORE the size is measured below: metadata.yaml
  // is written by the destructor.
  //
  // Hashing reads every storage file, and the store and the quota sweep wait on the
  // fault store. On the executor thread that would hold every fault manager service
  // and the capture subscriptions for as long as it takes, so the rest is the store
  // worker's. The row is stored only after the manifest is written, so a recording
  // is never listed before its manifest exists.
  RCLCPP_DEBUG(node_->get_logger(), "Post-fault window of '%s' closed, recording '%s' waits for the store",
               to_close->recording.fault_id.fault_code.c_str(), to_close->recording.bag_path.c_str());
  close_ended_recording(std::move(*to_close));
}

void RosbagCapture::store_closed_recording(const ClosedRecording & recording) {
  try {
    const std::string & bag_path = recording.bag_path;
    write_manifest(bag_path, recording.created_at_ns);
    size_t bag_size = calculate_bag_size(bag_path);

    RosbagFileInfo info;
    info.recording_id = rosbag_recording_id(bag_path);
    info.file_path = bag_path;
    info.format = config_.format;
    // The real span of the recording, not the configured pre+post window. A
    // post-fault-only bag reports roughly duration_after_sec, and a bag flushed from
    // a partly-filled buffer reports what it holds.
    info.duration_sec = recording.duration_sec;
    info.size_bytes = bag_size;
    info.created_at_ns = recording.created_at_ns;
    // One recording, one row per fault it covers: the correlated faults that
    // confirmed inside this window each need their own lookup key to serve it. Which
    // of them still get one is decided in store_rows_or_discard_bag().
    std::vector<RosbagFileInfo> rows;
    if (!recording.fault_id.fault_code.empty()) {
      info.fault_code = recording.fault_id.fault_code;
      info.owner = recording.fault_id.owner;
      rows.push_back(info);
    }
    for (const auto & attached_id : recording.attached_ids) {
      info.fault_code = attached_id.fault_code;
      info.owner = attached_id.owner;
      rows.push_back(info);
    }

    if (store_rows_or_discard_bag(std::move(rows), bag_path, recording.delete_generations)) {
      RCLCPP_INFO(node_->get_logger(), "Bag file completed: %s (%.2f MB, %.1fs, %zu attached fault(s))",
                  bag_path.c_str(), static_cast<double>(bag_size) / (1024.0 * 1024.0), info.duration_sec,
                  recording.attached_ids.size());
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "Failed to store recording '%s': %s", recording.bag_path.c_str(), e.what());
  } catch (...) {
    RCLCPP_WARN(node_->get_logger(), "Failed to store recording '%s': unknown exception", recording.bag_path.c_str());
  }
}

std::optional<std::string> RosbagCapture::default_storage_probe(const std::string & format) const {
  // Probe the plugin by opening a throwaway bag. Returns the failure reason (never
  // throws) when the plugin is missing or unusable, so the caller can fall back or
  // self-disable instead of crashing.
  // Unique per CALL, not per process. Two captures being constructed at the same
  // time - a second FaultManagerNode, or one created while another records - each
  // probe both backends, and a path keyed only by pid put them in the same
  // directory: one probe's remove_all() below then deletes the bag the other is
  // still writing. rosbag2 writes metadata.yaml from ~Writer, so that lands as an
  // exception escaping a destructor rather than as a probe failure this function
  // could report. plugin_mutex() serialises the open and the close, but the
  // remove_all() is deliberately outside it, so the paths have to differ.
  static std::atomic<uint64_t> probe_seq{0};
  const std::string test_path = std::filesystem::temp_directory_path().string() + "/.rosbag_format_test_" +
                                std::to_string(getpid()) + "_" +
                                std::to_string(probe_seq.fetch_add(1, std::memory_order_relaxed));

  std::optional<std::string> error;
  {
    // The probe loads and unloads a storage plugin exactly like a real recording
    // does, so it takes the same lock. It ran unsynchronized before, which left the
    // whole hazard open on the one path most likely to hit it: a fault manager
    // constructed while another one is recording probes both formats back to back,
    // and construction is precisely when a second capture appears in the process.
    // The guard is outside the try so the throwaway writer, declared inside, is
    // destroyed under it on the failure path too.
    std::lock_guard<std::mutex> plock(plugin_mutex());
    try {
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions opts;
      opts.uri = test_path;
      opts.storage_id = format;
      writer.open(opts);
    } catch (const std::exception & e) {
      // Keep the reason (plugin missing vs. I/O / permission) for the caller's log.
      error = e.what();
    }
  }

  std::error_code ec;
  std::filesystem::remove_all(test_path, ec);
  return error;
}

}  // namespace ros2_medkit_fault_manager
