// Copyright 2025 mfaferek93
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

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/bag_metadata.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include "rclcpp/rclcpp.hpp"
#include "medkit_test/wait_until.hpp"
#include "rcutils/logging.h"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/recording_manifest.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_served_size.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/ros2/system_wall_clock.hpp"
#include "ros2_medkit_fault_manager/rosbag_capture.hpp"
#include "ros2_medkit_fault_manager/snapshot_capture.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"
#include "test_log_sink.hpp"
#include "test_rosbag_rows.hpp"

using ros2_medkit_fault_manager::FaultId;
using ros2_medkit_fault_manager::FaultStorage;
using ros2_medkit_fault_manager::InMemoryFaultStorage;
using ros2_medkit_fault_manager::RetentionWorker;
using ros2_medkit_fault_manager::RosbagApplyResult;
using ros2_medkit_fault_manager::RosbagCapture;
using ros2_medkit_fault_manager::RosbagChangeSet;
using ros2_medkit_fault_manager::RosbagConfig;
using ros2_medkit_fault_manager::SnapshotConfig;
using ros2_medkit_fault_manager::core::RosbagRetention;
using ros2_medkit_fault_manager::core::RosbagRetentionLimits;

namespace {

/// Runs the ready work of @p node once. rclcpp::spin_some(node) is deprecated on Lyrical.
void spin_some_once(const rclcpp::Node::SharedPtr & node) {
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_some();
  executor.remove_node(node);
}

/// Every record this suite drives belongs to one owner. These tests are about the
/// recording state machine and the bag lifecycle, which the record identity does not
/// change. The cross-owner cases live with the storage and node tests.
constexpr const char * kOwner = "/reporter";

FaultId rec(const std::string & code) {
  return FaultId{code, kOwner};
}

/// Captures rcutils log output while alive and restores the console handler on
/// every exit path - leaving the process-global handler installed would swallow
/// the output of every later case in this binary.
///
/// The handler is a plain C function pointer with no user-data slot, so the live
/// capture is reached through a file-static. Only the test thread logs in the
/// cases that use this, but the pointer is atomic because the handler is
/// process-global and other threads in this binary do log.
class LogCapture {
 public:
  LogCapture() {
    active().store(this);
    rcutils_logging_set_output_handler(&LogCapture::handler);
  }
  ~LogCapture() {
    rcutils_logging_set_output_handler(rcutils_logging_console_output_handler);
    active().store(nullptr);
  }
  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;
  LogCapture(LogCapture &&) = delete;
  LogCapture & operator=(LogCapture &&) = delete;

  /// How many captured lines contain `needle`.
  int count(const std::string & needle) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [&needle](const Line & line) {
      return line.text.find(needle) != std::string::npos;
    }));
  }

  /// How many captured lines have `severity` (an RCUTILS_LOG_SEVERITY value).
  int count_at(int severity) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [severity](const Line & line) {
      return line.severity == severity;
    }));
  }

 private:
  static std::atomic<LogCapture *> & active() {
    static std::atomic<LogCapture *> current{nullptr};
    return current;
  }

  struct Line {
    int severity;
    std::string text;
  };

  static void handler(const rcutils_log_location_t * /*location*/, int severity, const char * /*name*/,
                      rcutils_time_point_value_t /*timestamp*/, const char * format, va_list * args) {
    char buf[1024];
    va_list copy;
    va_copy(copy, *args);
    // The format string arrives from the logging call site through the handler
    // signature, so there is no literal to write here. The build runs
    // -Werror=format=2; GCC exempts va_list-taking formatters from
    // -Wformat-nonliteral, clang does not, and clang-tidy does not honour
    // suppression comments for a diagnostic raised as an error. Scoped to the
    // single call.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
    vsnprintf(buf, sizeof(buf), format, copy);
#pragma GCC diagnostic pop
    va_end(copy);
    LogCapture * capture = active().load();
    if (capture == nullptr) {
      return;
    }
    std::lock_guard<std::mutex> lk(capture->mutex_);
    capture->lines_.push_back({severity, buf});
  }

  mutable std::mutex mutex_;
  std::vector<Line> lines_;
};

/// The apt package name the storage warnings must name for `format`, built the
/// same way the code under test builds it so the assertion does not have to
/// hardcode a distro.
std::string expected_storage_package(const std::string & format) {
  const char * distro = std::getenv("ROS_DISTRO");
  const std::string d = (distro != nullptr && *distro != '\0') ? distro : "$ROS_DISTRO";
  return (format == "mcap") ? "ros-" + d + "-rosbag2-storage-mcap" : "ros-" + d + "-rosbag2-storage-default-plugins";
}

/// Multiplier for the wall-clock window and throughput thresholds
/// ConcurrentCapturesInOneProcessSurviveEachOthersPluginTraffic asserts. The
/// sanitizer CI jobs run this suite too, and an ASan/TSan-instrumented open/
/// close/dlclose cycle does materially less work per wall-clock second, so a
/// window or a throughput floor that is tight unsanitized can go unmet under
/// instrumentation for a reason that has nothing to do with the plugin-loader
/// race the test exists to catch. Mirrors test_cancel_outcomes.cpp's reader in
/// ros2_medkit_gateway (same variable, same jobs, same semantics): the
/// sanitizer jobs export MEDKIT_TEST_TIME_SCALE with the same factor they
/// apply to every ctest TIMEOUT; unset / unparseable / below 1 means no
/// scaling, so the normal job keeps the tight window and thresholds.
double test_time_scale() {
  const char * raw = std::getenv("MEDKIT_TEST_TIME_SCALE");
  if (raw == nullptr) {
    return 1.0;
  }
  try {
    const double scale = std::stod(raw);
    return scale >= 1.0 ? scale : 1.0;
  } catch (const std::exception &) {
    return 1.0;
  }
}

/// Scale a wall-clock budget by test_time_scale().
std::chrono::milliseconds scaled(std::chrono::milliseconds base) {
  return std::chrono::milliseconds{static_cast<std::int64_t>(static_cast<double>(base.count()) * test_time_scale())};
}

/// Scale a throughput floor by test_time_scale(), so a longer scaled window still
/// demands proportionally as much work, not just a longer wait for the same count.
int scaled(int base) {
  return static_cast<int>(static_cast<double>(base) * test_time_scale());
}

/// System wall clock plus an offset the test moves at run time. Counts its reads.
class SteppedWallClock : public ros2_medkit_fault_manager::core::WallClock {
 public:
  int64_t now_ns() const override {
    reads_.fetch_add(1);
    return system_.now_ns() + offset_ns_.load();
  }

  void step(std::chrono::nanoseconds delta) {
    offset_ns_.fetch_add(delta.count());
  }

  uint64_t reads() const {
    return reads_.load();
  }

 private:
  ros2_medkit_fault_manager::ros2::SystemWallClock system_;
  std::atomic<int64_t> offset_ns_{0};
  mutable std::atomic<uint64_t> reads_{0};
};

/// Runs a hook at its next read. The first read of a confirmation comes right
/// after the ring buffer is taken, before anything is written.
class HookedWallClock : public SteppedWallClock {
 public:
  int64_t now_ns() const override {
    if (hook_ && skip_-- == 0) {
      const auto hook = std::exchange(hook_, nullptr);
      hook();
    }
    return SteppedWallClock::now_ns();
  }

  /// Run @p hook at the next read, or @p skip reads later.
  void at_next_read(std::function<void()> hook, int skip = 0) {
    hook_ = std::move(hook);
    skip_ = skip;
  }

 private:
  mutable std::function<void()> hook_;
  mutable int skip_{0};
};

/// Reads of a confirmation before it touches the ring buffer: the stamps of its freeze-frame and
/// topology records.
constexpr int kReadsBeforeFlush = 2;

}  // namespace

class RosbagCaptureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_rosbag_capture_node");
    storage_ = std::make_unique<InMemoryFaultStorage>();

    // Per process, so concurrent runs of this suite do not delete each other's bags.
    temp_dir_ = std::filesystem::temp_directory_path() / ("rosbag_capture_test_" + std::to_string(::getpid()));
    std::filesystem::create_directories(temp_dir_);
  }

  void TearDown() override {
    node_.reset();
    storage_.reset();
    rclcpp::shutdown();

    // Clean up temp directory
    std::error_code ec;
    std::filesystem::remove_all(temp_dir_, ec);
  }

  RosbagConfig create_rosbag_config(bool enabled = true) {
    RosbagConfig config;
    config.enabled = enabled;
    config.duration_sec = 2.0;
    config.duration_after_sec = 0.5;
    config.topics = "all";
    config.format = "mcap";
    config.storage_path = temp_dir_.string();
    config.max_bag_size_mb = 10;
    config.max_total_storage_mb = 50;
    config.auto_cleanup = true;
    return config;
  }

  SnapshotConfig create_snapshot_config() {
    SnapshotConfig config;
    config.enabled = true;
    config.default_topics = {"/test_topic"};
    return config;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<InMemoryFaultStorage> storage_;
  std::filesystem::path temp_dir_;
};

// Constructor tests

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConstructorRequiresValidNode) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  EXPECT_THROW(RosbagCapture(nullptr, storage_.get(), rosbag_config, snapshot_config), std::invalid_argument);
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConstructorRequiresValidStorage) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  EXPECT_THROW(RosbagCapture(node_.get(), nullptr, rosbag_config, snapshot_config), std::invalid_argument);
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConstructorSucceedsWithValidParams) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConstructorWithDisabledRosbag) {
  auto rosbag_config = create_rosbag_config(false);
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, DefaultFormatIsMcap) {
  // mcap is what Foxglove and Lichtblick open without conversion, and what
  // rosbag2 itself defaults to since Iron. A silent drift back to sqlite3 would
  // hand operators a black box their viewer cannot read.
  RosbagConfig defaults;
  EXPECT_EQ(defaults.format, "mcap");
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConstructorFallsBackOnUnknownFormat) {
  // An unknown format string must NOT terminate the node: it normalises to
  // "sqlite3" before any probe runs. The probe is injected and reports every
  // backend usable, so no fallback can move the format afterwards and the
  // assertion pins normalisation and nothing else.
  //
  // The real probe cannot be used here. An unknown format reaches "sqlite3"
  // down a second path with it - its own probe fails, and because the format
  // is not literally "sqlite3" the fallback picks sqlite3 - so the two paths
  // are indistinguishable by the resolved value and the assertion would hold
  // whether normalisation ran or not.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "invalid_format";
  auto snapshot_config = create_snapshot_config();
  RosbagCapture::StorageProbeFn all_usable = [](const std::string &) -> std::optional<std::string> {
    return std::nullopt;
  };
  std::shared_ptr<RosbagCapture> rb;
  EXPECT_NO_THROW(
      rb = std::make_shared<RosbagCapture>(node_.get(), storage_.get(), rosbag_config, snapshot_config, all_usable));
  ASSERT_NE(rb, nullptr);
  EXPECT_TRUE(rb->is_enabled());
  EXPECT_EQ(rb->config().format, "sqlite3");
}

// The crash-safety branches below force the storage probe via an injected double,
// because mcap is installed in CI so the real probe cannot reach them there.

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConfiguredFormatUnavailableFallsBackToSqlite3) {
  // A known format (mcap) whose plugin is unavailable degrades to sqlite3 and
  // capture stays enabled - the exact scenario the crash-safety change exists for.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "mcap";
  auto snapshot_config = create_snapshot_config();
  RosbagCapture::StorageProbeFn probe = [](const std::string & f) -> std::optional<std::string> {
    if (f == "mcap") {
      return std::string("simulated: mcap plugin not found");
    }
    return std::nullopt;  // sqlite3 usable
  };
  std::shared_ptr<RosbagCapture> rb;
  EXPECT_NO_THROW(
      rb = std::make_shared<RosbagCapture>(node_.get(), storage_.get(), rosbag_config, snapshot_config, probe));
  ASSERT_NE(rb, nullptr);
  EXPECT_TRUE(rb->is_enabled());
  EXPECT_EQ(rb->config().format, "sqlite3");
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConfiguredSqlite3UnavailableFallsBackToMcap) {
  // The symmetric case of the fallback above: a known format (sqlite3) whose
  // plugin is unavailable degrades to mcap and capture stays enabled. Neither
  // backend is privileged - whichever is configured falls back to the other,
  // not always to sqlite3.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "sqlite3";
  auto snapshot_config = create_snapshot_config();
  RosbagCapture::StorageProbeFn probe = [](const std::string & f) -> std::optional<std::string> {
    if (f == "sqlite3") {
      return std::string("simulated: sqlite3 plugin not found");
    }
    return std::nullopt;  // mcap usable
  };
  std::shared_ptr<RosbagCapture> rb;
  EXPECT_NO_THROW(
      rb = std::make_shared<RosbagCapture>(node_.get(), storage_.get(), rosbag_config, snapshot_config, probe));
  ASSERT_NE(rb, nullptr);
  EXPECT_TRUE(rb->is_enabled());
  EXPECT_EQ(rb->config().format, "mcap");
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, NoUsableBackendDisablesCaptureWithoutCrashing) {
  // When neither the configured format nor sqlite3 is usable, capture self-disables
  // and the node keeps running (no throw out of the constructor).
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "mcap";
  auto snapshot_config = create_snapshot_config();
  RosbagCapture::StorageProbeFn probe = [](const std::string &) -> std::optional<std::string> {
    return std::string("simulated: backend unavailable");
  };
  std::shared_ptr<RosbagCapture> rb;
  EXPECT_NO_THROW(
      rb = std::make_shared<RosbagCapture>(node_.get(), storage_.get(), rosbag_config, snapshot_config, probe));
  ASSERT_NE(rb, nullptr);
  EXPECT_FALSE(rb->is_enabled());
}

TEST_F(RosbagCaptureTest, StorageWarningsNameInstallablePackages) {
  // Both warnings that report an unavailable backend have to name what an
  // operator installs, which is the apt package - not the ROS package name,
  // which differs from it by the distro prefix and by underscore-versus-hyphen
  // and leaves the reader to work out the translation.
  auto snapshot_config = create_snapshot_config();
  const std::string mcap_package = expected_storage_package("mcap");
  const std::string sqlite_package = expected_storage_package("sqlite3");

  // Neither backend loads: capture disables, and the message names both packages.
  {
    auto rosbag_config = create_rosbag_config();
    rosbag_config.format = "mcap";
    RosbagCapture::StorageProbeFn none_usable = [](const std::string &) -> std::optional<std::string> {
      return std::string("simulated: backend unavailable");
    };
    LogCapture logs;
    RosbagCapture rb(node_.get(), storage_.get(), rosbag_config, snapshot_config, none_usable);
    ASSERT_FALSE(rb.is_enabled());
    EXPECT_EQ(logs.count("install " + mcap_package + " " + sqlite_package), 1);
  }

  // Only the configured backend fails: capture falls back, and the message names
  // the package for the format the operator asked for and lost.
  {
    auto rosbag_config = create_rosbag_config();
    rosbag_config.format = "mcap";
    RosbagCapture::StorageProbeFn mcap_missing = [](const std::string & f) -> std::optional<std::string> {
      return (f == "mcap") ? std::optional<std::string>("simulated: mcap plugin not found") : std::nullopt;
    };
    LogCapture logs;
    RosbagCapture rb(node_.get(), storage_.get(), rosbag_config, snapshot_config, mcap_missing);
    ASSERT_TRUE(rb.is_enabled());
    EXPECT_EQ(logs.count("install " + mcap_package), 1);
  }

  // The symmetric fallback, so neither package name can be hardcoded and pass.
  {
    auto rosbag_config = create_rosbag_config();
    rosbag_config.format = "sqlite3";
    RosbagCapture::StorageProbeFn sqlite_missing = [](const std::string & f) -> std::optional<std::string> {
      return (f == "sqlite3") ? std::optional<std::string>("simulated: sqlite3 plugin not found") : std::nullopt;
    };
    LogCapture logs;
    RosbagCapture rb(node_.get(), storage_.get(), rosbag_config, snapshot_config, sqlite_missing);
    ASSERT_TRUE(rb.is_enabled());
    EXPECT_EQ(logs.count("install " + sqlite_package), 1);
  }
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, Sqlite3BaselineUnavailableDisablesCapture) {
  // When sqlite3 is configured and neither it nor its mcap fallback loads,
  // capture self-disables rather than crashing the node - the symmetric case
  // of NoUsableBackendDisablesCaptureWithoutCrashing above, starting from
  // sqlite3 instead of mcap.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "sqlite3";
  auto snapshot_config = create_snapshot_config();
  RosbagCapture::StorageProbeFn probe = [](const std::string &) -> std::optional<std::string> {
    return std::string("simulated: rosbag2 base install broken");
  };
  std::shared_ptr<RosbagCapture> rb;
  EXPECT_NO_THROW(
      rb = std::make_shared<RosbagCapture>(node_.get(), storage_.get(), rosbag_config, snapshot_config, probe));
  ASSERT_NE(rb, nullptr);
  EXPECT_FALSE(rb->is_enabled());
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ConstructorAcceptsMcapFormat) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "mcap";
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// State management tests

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, IsEnabledReturnsConfigState) {
  auto rosbag_config = create_rosbag_config(true);
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture_enabled(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  EXPECT_TRUE(capture_enabled.is_enabled());

  rosbag_config.enabled = false;
  RosbagCapture capture_disabled(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  EXPECT_FALSE(capture_disabled.is_enabled());
}

TEST_F(RosbagCaptureTest, AutoStartsWhenNotLazy) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.lazy_start = false;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // With lazy_start=false, capture auto-starts on construction
  EXPECT_TRUE(capture.is_running());
}

TEST_F(RosbagCaptureTest, StartMakesRunning) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();
  EXPECT_TRUE(capture.is_running());
}

TEST_F(RosbagCaptureTest, StopMakesNotRunning) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();
  EXPECT_TRUE(capture.is_running());
  capture.stop();
  EXPECT_FALSE(capture.is_running());
}

TEST_F(RosbagCaptureTest, DoubleStartIsIdempotent) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();
  EXPECT_TRUE(capture.is_running());
  capture.start();  // Second start should not throw
  EXPECT_TRUE(capture.is_running());
}

TEST_F(RosbagCaptureTest, StopWithoutStartIsIdempotent) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  EXPECT_NO_THROW(capture.stop());  // Should not throw when already stopped
  EXPECT_FALSE(capture.is_running());
}

// Lazy start tests

TEST_F(RosbagCaptureTest, LazyStartDoesNotRunImmediately) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.lazy_start = true;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // With lazy_start, capture is not running until a fault triggers it
  // The start() would typically be called internally on fault
  EXPECT_FALSE(capture.is_running());
}

TEST_F(RosbagCaptureTest, NonLazyAutoStartsOnConstruction) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.lazy_start = false;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // With lazy_start=false, auto-starts immediately on construction
  EXPECT_TRUE(capture.is_running());
}

// Topic configuration tests

TEST_F(RosbagCaptureTest, AllTopicsMode) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "all";
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, ConfigTopicsMode) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "config";
  auto snapshot_config = create_snapshot_config();
  snapshot_config.default_topics = {"/topic1", "/topic2"};
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, ExplicitTopicsMode) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {"/topic1", "/topic2"};
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, ExcludeTopicsRespected) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "all";
  rosbag_config.exclude_topics = {"/rosout", "/parameter_events"};
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, EntityTopicsMode) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, QosMatchDisabledFallsBackToSensorData) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "all";
  rosbag_config.qos_match = false;
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, SensorTopicsExcludedByDefaultInBroadMode) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "all";
  rosbag_config.exclude_sensor_topics = true;
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST(RosbagHighBandwidthTopicTest, MatchesSensorStreamsButNotLookalikes) {
  // High-bandwidth sensor streams are classified as such.
  EXPECT_TRUE(RosbagCapture::is_high_bandwidth_topic("/camera/image_raw"));
  EXPECT_TRUE(RosbagCapture::is_high_bandwidth_topic("/image"));
  EXPECT_TRUE(RosbagCapture::is_high_bandwidth_topic("/points"));
  EXPECT_TRUE(RosbagCapture::is_high_bandwidth_topic("/camera/depth/points"));
  EXPECT_TRUE(RosbagCapture::is_high_bandwidth_topic("/camera/image_raw/compressed"));

  // Low-bandwidth lookalikes that merely contain the word must NOT be excluded.
  EXPECT_FALSE(RosbagCapture::is_high_bandwidth_topic("/waypoints"));
  EXPECT_FALSE(RosbagCapture::is_high_bandwidth_topic("/setpoints"));
  EXPECT_FALSE(RosbagCapture::is_high_bandwidth_topic("/keypoints"));
  EXPECT_FALSE(RosbagCapture::is_high_bandwidth_topic("/joint_states"));
  EXPECT_FALSE(RosbagCapture::is_high_bandwidth_topic("/cmd_vel"));
}

// === Reported size vs stored size ===
// A recording is stored as a directory and served as a single file. The row keeps the
// directory total, because that is what the recording costs against the storage quota
// (see ABoundaryRecordingSplitsAndReportsTheWholeBag, which pins that). What the API
// reports is the other number: the bytes a download of it transfers.

namespace {

/// A bag directory whose metadata.yaml is written by rosbag2's own MetadataIo, the document a real bag carries.
class ServedBytesBag {
 public:
  explicit ServedBytesBag(const std::string & label) {
    dir_ = std::filesystem::temp_directory_path() /
           ("served_bytes_" + std::to_string(::getpid()) + "_" + label + "_" + std::to_string(counter_++));
    std::filesystem::create_directories(dir_);
  }

  ~ServedBytesBag() {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }

  ServedBytesBag(const ServedBytesBag &) = delete;
  ServedBytesBag & operator=(const ServedBytesBag &) = delete;
  ServedBytesBag(ServedBytesBag &&) = delete;
  ServedBytesBag & operator=(ServedBytesBag &&) = delete;

  /// Write a storage file of @p bytes and return its name, relative to the bag.
  std::string add_storage_file(const std::string & name, size_t bytes) {
    std::ofstream out(dir_ / name, std::ios::binary);
    out << std::string(bytes, 'x');
    return name;
  }

  void write_metadata(const std::vector<std::string> & relative_file_paths) {
    rosbag2_storage::BagMetadata metadata;
    metadata.storage_identifier = "sqlite3";
    metadata.relative_file_paths = relative_file_paths;
    metadata.duration = std::chrono::nanoseconds(0);
    metadata.starting_time = std::chrono::time_point<std::chrono::high_resolution_clock>(std::chrono::nanoseconds(0));
    metadata.message_count = 0;
    rosbag2_storage::MetadataIo().write_metadata(dir_.string(), metadata);
  }

  /// What the row stores: every regular file under the directory.
  size_t directory_total() const {
    size_t total = 0;
    for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_)) {
      if (entry.is_regular_file()) {
        total += entry.file_size();
      }
    }
    return total;
  }

  size_t file_size_of(const std::string & name) const {
    return std::filesystem::file_size(dir_ / name);
  }

  const std::filesystem::path & dir() const {
    return dir_;
  }
  std::string path() const {
    return dir_.string();
  }

 private:
  std::filesystem::path dir_;
  static int counter_;
};

int ServedBytesBag::counter_ = 0;

}  // namespace

TEST(RosbagServedBytesTest, ReportsTheStorageFileNotTheDirectoryTotal) {
  ServedBytesBag bag("single");
  const std::string db3 = bag.add_storage_file("recording_0.db3", 4096);
  bag.write_metadata({db3});

  const size_t served = bag.file_size_of(db3);
  const size_t stored_total = bag.directory_total();
  // Not vacuous: metadata.yaml is on disk too, so the two numbers really differ.
  ASSERT_GT(stored_total, served) << "metadata.yaml did not land, so there is nothing to tell apart";

  EXPECT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), served)
      << "the reported size must be what a download transfers";
  EXPECT_NE(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), stored_total)
      << "metadata.yaml is not served, so it must not be counted";
}

TEST(RosbagServedBytesTest, AnUnreadableMetadataFallsBackToTheStoredTotalNotToZero) {
  // Positive control on the same harness: with the metadata intact this bag does
  // answer with its storage file, so a fallback below is the damaged metadata and
  // not a helper that never resolves anything.
  ServedBytesBag bag("damaged");
  const std::string db3 = bag.add_storage_file("recording_0.db3", 2048);
  bag.write_metadata({db3});
  const size_t stored_total = bag.directory_total();
  ASSERT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), bag.file_size_of(db3))
      << "control: an intact bag resolves its storage file";

  // Now break only the metadata, leaving the storage file untouched.
  {
    std::ofstream out(bag.dir() / "metadata.yaml", std::ios::binary | std::ios::trunc);
    out << "rosbag2_bagfile_information: [this is not a mapping\n";
  }
  const size_t stored_total_after = bag.directory_total();
  EXPECT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total_after), stored_total_after)
      << "an unparseable metadata.yaml falls back to the stored total";
  EXPECT_NE(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total_after), 0u)
      << "and never to zero, which would describe the recording as empty";
}

TEST(RosbagServedBytesTest, AMissingMetadataFallsBackToTheStoredTotal) {
  // A bag written before metadata was kept, or one whose metadata was lost.
  ServedBytesBag bag("nometa");
  bag.add_storage_file("recording_0.db3", 1024);
  const size_t stored_total = bag.directory_total();

  EXPECT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), stored_total);
}

TEST(RosbagServedBytesTest, ANamedFileThatIsNotOnDiskFallsBackToTheStoredTotal) {
  ServedBytesBag bag("ghost");
  bag.add_storage_file("recording_0.db3", 1024);
  bag.write_metadata({"recording_1.db3"});  // names a segment that was never written
  const size_t stored_total = bag.directory_total();

  EXPECT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), stored_total);
}

namespace {

/// A name the size helper follows only when it lands on a storage file inside the
/// bag directory. Every case below is checked twice on one bag: first with an
/// in-bag name, which must answer with that file, and then with @p
/// unfollowable_name, which must answer with the stored total. The control is what
/// separates the rule from a metadata document rosbag2 wrote but cannot read back -
/// both would fall back, for entirely different reasons.
void expect_unfollowable_name_falls_back(ServedBytesBag & bag, const std::string & unfollowable_name,
                                         const std::string & in_bag_name) {
  bag.write_metadata({in_bag_name});
  ASSERT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), bag.directory_total()),
            bag.file_size_of(in_bag_name))
      << "the in-bag control name was not followed, so this bag says nothing about " << unfollowable_name;

  bag.write_metadata({unfollowable_name});
  const size_t stored_total = bag.directory_total();
  EXPECT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), stored_total)
      << "a name pointing outside the bag was measured as the recording: " << unfollowable_name;
}

}  // namespace

// A name in metadata.yaml decides which file on the host this helper measures and
// reports as the recording's size, so it is followed only when it lands on a
// storage file that is a direct child of the bag directory. Path concatenation
// enforces none of that: an absolute name replaces the bag directory and a `..`
// name climbs out of it.
TEST(RosbagServedBytesTest, ANameThatClimbsOutOfTheBagFallsBackToTheStoredTotal) {
  ServedBytesBag bag("escape");
  const std::string in_bag = bag.add_storage_file("recording_0.db3", 4096);

  const std::string outside_name = "served_bytes_outside_" + std::to_string(::getpid()) + ".db3";
  const auto outside = bag.dir().parent_path() / outside_name;
  {
    std::ofstream out(outside, std::ios::binary);
    out << std::string(8192, 'o');
  }
  ASSERT_TRUE(std::filesystem::is_regular_file(outside)) << "the file the name points at was not created";

  expect_unfollowable_name_falls_back(bag, "../" + outside_name, in_bag);

  std::error_code ec;
  std::filesystem::remove(outside, ec);
}

TEST(RosbagServedBytesTest, AnAbsoluteNameFallsBackToTheStoredTotal) {
  ServedBytesBag bag("absolute");
  const std::string in_bag = bag.add_storage_file("recording_0.db3", 4096);

  ServedBytesBag elsewhere("absolute_target");
  elsewhere.add_storage_file("recording_0.db3", 8192);
  const std::string absolute_name = (elsewhere.dir() / "recording_0.db3").string();
  ASSERT_TRUE(std::filesystem::is_regular_file(absolute_name));
  expect_unfollowable_name_falls_back(bag, absolute_name, in_bag);

  // A host file that is not a recording at all, which is what an absolute name
  // reaches for when this is an attack and not a stale bag.
  expect_unfollowable_name_falls_back(bag, "/etc/hostname", in_bag);
}

TEST(RosbagServedBytesTest, ANameInASubdirectoryFallsBackToTheStoredTotal) {
  ServedBytesBag bag("nested");
  const std::string in_bag = bag.add_storage_file("recording_0.db3", 4096);

  std::filesystem::create_directories(bag.dir() / "sub");
  {
    std::ofstream out(bag.dir() / "sub" / "segment.db3", std::ios::binary);
    out << std::string(8192, 's');
  }
  ASSERT_TRUE(std::filesystem::is_regular_file(bag.dir() / "sub" / "segment.db3"));
  expect_unfollowable_name_falls_back(bag, "sub/segment.db3", in_bag);
}

TEST(RosbagServedBytesTest, ANameWithoutAStorageExtensionFallsBackToTheStoredTotal) {
  ServedBytesBag bag("text");
  const std::string in_bag = bag.add_storage_file("recording_0.db3", 4096);
  bag.add_storage_file("recording_0.txt", 8192);
  ASSERT_TRUE(std::filesystem::is_regular_file(bag.dir() / "recording_0.txt"));
  expect_unfollowable_name_falls_back(bag, "recording_0.txt", in_bag);
}

TEST(RosbagServedBytesTest, ASingleNamedFileIsSizedEvenWithAStrayFileBesideIt) {
  // A leftover segment or a copy sitting beside the recording must not change
  // which file is measured. The metadata names one file and that is the file.
  //
  // This is also the fault manager's half of a cross-package agreement: the
  // gateway sizes the same directory shape through its own resolver, and its
  // TheMetadataNamesTheStorageFileRatherThanDirectoryOrder pins the same rule:
  // the size follows the file the metadata names, whichever file the directory
  // yields first. Directory order decided the gateway's answer until it read
  // this field too, and the two sides reported different sizes for one recording.
  ServedBytesBag bag("stray");
  const std::string named = bag.add_storage_file("recording_0.db3", 4096);
  bag.add_storage_file("recording_1.db3", 65536);
  bag.write_metadata({named});
  const size_t stored_total = bag.directory_total();

  const size_t reported = ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total);
  EXPECT_EQ(reported, bag.file_size_of(named));
  EXPECT_EQ(reported, 4096u) << "the rule the gateway's listing follows for this shape: the file the bag names";
  EXPECT_NE(reported, bag.file_size_of("recording_1.db3")) << "the stray file is not the recording";
  EXPECT_NE(reported, stored_total);
}

TEST(RosbagServedBytesTest, ASplitRecordingIsSizedByTheSumOfItsNamedFiles) {
  // Past max_bag_size_mb rosbag2 splits a recording across several storage files.
  // The size is the sum of the files metadata.yaml names, which is the manifest's
  // total_bytes, without metadata.yaml itself.
  ServedBytesBag bag("split");
  const std::string first = bag.add_storage_file("recording_0.db3", 4096);
  const std::string second = bag.add_storage_file("recording_1.db3", 2048);
  bag.write_metadata({first, second});
  const size_t stored_total = bag.directory_total();
  ASSERT_GT(stored_total, 4096u + 2048u) << "metadata.yaml has to make the two totals differ";

  const size_t reported = ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total);
  EXPECT_EQ(reported, 4096u + 2048u);
  EXPECT_NE(reported, bag.file_size_of(first)) << "one segment is not the recording";

  // A named file that cannot be measured leaves no sum, so the stored total stands.
  std::filesystem::remove(std::filesystem::path(bag.path()) / second);
  EXPECT_EQ(ros2_medkit_fault_manager::core::rosbag_served_bytes(bag.path(), stored_total), stored_total);
}

// Fault lifecycle tests

TEST_F(RosbagCaptureTest, OnFaultPrefailedWhileDisabled) {
  auto rosbag_config = create_rosbag_config(false);
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // Should not throw when disabled
  EXPECT_NO_THROW(capture.on_fault_prefailed(rec("TEST_FAULT")));
}

TEST_F(RosbagCaptureTest, OnFaultConfirmedWhileDisabled) {
  auto rosbag_config = create_rosbag_config(false);
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // Should not throw when disabled
  EXPECT_NO_THROW(capture.on_fault_confirmed(rec("TEST_FAULT")));
}

TEST_F(RosbagCaptureTest, OnFaultClearedWhileDisabled) {
  auto rosbag_config = create_rosbag_config(false);
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // Should not throw when disabled
  EXPECT_NO_THROW(capture.on_fault_cleared(rec("TEST_FAULT")));
}

TEST_F(RosbagCaptureTest, OnFaultPrefailedStartsLazyCapture) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.lazy_start = true;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  EXPECT_FALSE(capture.is_running());
  capture.on_fault_prefailed(rec("TEST_FAULT"));
  EXPECT_TRUE(capture.is_running());
}

// Storage path tests

TEST_F(RosbagCaptureTest, DefaultStoragePathUsed) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.storage_path = "";  // Empty = use default
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, CustomStoragePathAccepted) {
  auto rosbag_config = create_rosbag_config();
  auto custom_path = temp_dir_ / "custom";
  rosbag_config.storage_path = custom_path.string();
  auto snapshot_config = create_snapshot_config();
  // Storage path creation happens when bag is written, not on construction
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// Format tests

TEST_F(RosbagCaptureTest, McapFormatAccepted) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.format = "mcap";
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// Duration configuration tests

TEST_F(RosbagCaptureTest, ZeroDurationHandled) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 0.0;
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, NegativeDurationClamped) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = -1.0;
  rosbag_config.duration_after_sec = -1.0;
  auto snapshot_config = create_snapshot_config();
  // Should not throw, negative values should be handled gracefully
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// Size limits tests

TEST_F(RosbagCaptureTest, ZeroMaxBagSizeHandled) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.max_bag_size_mb = 0;
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

TEST_F(RosbagCaptureTest, ZeroMaxTotalStorageHandled) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.max_total_storage_mb = 0;
  auto snapshot_config = create_snapshot_config();
  EXPECT_NO_THROW(RosbagCapture(node_.get(), storage_.get(), rosbag_config, snapshot_config));
}

// Quota accounting for shared bags: a burst of correlated faults confirming in
// one post-roll window produces one recording with one row per fault, so the
// quota must count it once and eviction must free it once.

TEST_F(RosbagCaptureTest, SharedBagTotalTakesTheLargestRowPerPath) {
  // Rows of one recording can transiently disagree on size while it is being
  // finalised. Undercounting there would pass the quota while a bigger bag sits
  // on disk, so the total takes the largest row - same as the SQLite MAX().
  // Two bags with opposite code orderings, because rows iterate by fault code:
  // whichever way the map runs, last-write-wins gets one of them wrong.
  auto store = [this](const char * code, const char * path, size_t bytes) {
    ros2_medkit_fault_manager::RosbagFileInfo info;
    info.fault_code = code;
    info.owner = kOwner;
    info.file_path = path;
    info.format = "mcap";
    info.duration_sec = 5.0;
    info.size_bytes = bytes;
    info.created_at_ns = 1000;
    seed_rosbag_rows(*storage_, {info});
  };

  store("AAA_BIG", "/tmp/shared_bag_a", 4096);
  store("ZZZ_SMALL", "/tmp/shared_bag_a", 512);
  store("BBB_SMALL", "/tmp/shared_bag_b", 256);
  store("YYY_BIG", "/tmp/shared_bag_b", 2048);

  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 4096u + 2048u);
}

TEST_F(RosbagCaptureTest, EvictionFreesASharedBagOnceAndKeepsTheQuotaHonest) {
  // Deleting a single row of a shared bag leaves the directory on disk (a sibling
  // still points at it), so crediting its bytes per row would satisfy the quota
  // on paper only and stop the eviction while storage is still over budget.
  const auto shared_path = (temp_dir_ / "shared_bag").string();
  const auto solo_path = (temp_dir_ / "solo_bag").string();
  std::filesystem::create_directories(shared_path);
  std::filesystem::create_directories(solo_path);

  ros2_medkit_fault_manager::RosbagFileInfo shared;
  shared.file_path = shared_path;
  shared.format = "mcap";
  shared.duration_sec = 5.0;
  shared.size_bytes = 1000;
  shared.created_at_ns = 1000;
  for (const char * code : {"ROOT_CAUSE", "CORRELATED_A", "CORRELATED_B"}) {
    shared.fault_code = code;
    seed_rosbag_rows(*storage_, {shared});
  }

  ros2_medkit_fault_manager::RosbagFileInfo solo;
  solo.fault_code = "UNRELATED";
  solo.owner = kOwner;
  solo.file_path = solo_path;
  solo.format = "mcap";
  solo.duration_sec = 5.0;
  solo.size_bytes = 600;
  solo.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {solo});

  ASSERT_EQ(storage_->get_total_rosbag_storage_bytes(), 1600u);

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(1000);
  expect_unlinkable(evicted);

  // The oldest bag goes as a unit, taking all three of its rows with it, and the
  // freed bytes match what actually left the disk.
  EXPECT_EQ(evicted, std::vector<std::string>{shared_path});
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 600u);
  EXPECT_TRUE(listed(evicted, shared_path));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("ROOT_CAUSE")).has_value());
  EXPECT_FALSE(storage_->get_rosbag_file(rec("CORRELATED_A")).has_value());
  EXPECT_FALSE(storage_->get_rosbag_file(rec("CORRELATED_B")).has_value());

  // The newer bag fits under the quota and must survive.
  EXPECT_TRUE(storage_->get_rosbag_file(rec("UNRELATED")).has_value());
  EXPECT_FALSE(listed(evicted, solo_path));
}

TEST_F(RosbagCaptureTest, EvictionKeepsGoingWhenTheSharedBagIsNotEnough) {
  // The shared bag's rows disagree on size (a recording being finalised), and
  // their per-row sum (900) far exceeds what deleting the bag really frees
  // (MAX = 500). An eviction crediting bytes per row would believe itself under
  // the 300-byte quota after the first bag and stop while the solo bag still
  // blows it; grouping by path keeps the running total honest and forces the
  // second eviction.
  const auto shared_path = (temp_dir_ / "shared_bag").string();
  const auto solo_path = (temp_dir_ / "solo_bag").string();
  std::filesystem::create_directories(shared_path);
  std::filesystem::create_directories(solo_path);

  ros2_medkit_fault_manager::RosbagFileInfo shared;
  shared.file_path = shared_path;
  shared.format = "mcap";
  shared.duration_sec = 5.0;
  shared.created_at_ns = 1000;
  shared.fault_code = "ROOT_CAUSE";
  shared.owner = kOwner;
  shared.size_bytes = 500;
  seed_rosbag_rows(*storage_, {shared});
  shared.fault_code = "CORRELATED_A";
  shared.owner = kOwner;
  shared.size_bytes = 400;
  seed_rosbag_rows(*storage_, {shared});

  ros2_medkit_fault_manager::RosbagFileInfo solo;
  solo.fault_code = "UNRELATED";
  solo.owner = kOwner;
  solo.file_path = solo_path;
  solo.format = "mcap";
  solo.duration_sec = 5.0;
  solo.size_bytes = 400;
  solo.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {solo});

  ASSERT_EQ(storage_->get_total_rosbag_storage_bytes(), 900u);

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(300);
  expect_unlinkable(evicted);

  EXPECT_EQ(evicted, (std::vector<std::string>{shared_path, solo_path}));
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 0u);
  EXPECT_TRUE(listed(evicted, shared_path));
  EXPECT_TRUE(listed(evicted, solo_path));
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, EvictionNeverDeletesTheRecordingJustStored) {
  // A recording larger than the whole quota is the newest row, so an oldest-first
  // sweep that stops only under the quota would delete it right after it was written.
  const auto older_path = (temp_dir_ / "fault_OLDER_1000").string();
  const auto newest_path = (temp_dir_ / "fault_NEWEST_2000").string();
  std::filesystem::create_directories(older_path);
  std::filesystem::create_directories(newest_path);

  ros2_medkit_fault_manager::RosbagFileInfo older;
  older.fault_code = "OLDER";
  older.owner = kOwner;
  older.file_path = older_path;
  older.format = "mcap";
  older.size_bytes = 300;
  older.created_at_ns = 1000;
  seed_rosbag_rows(*storage_, {older});

  ros2_medkit_fault_manager::RosbagFileInfo newest;
  newest.fault_code = "NEWEST";
  newest.owner = kOwner;
  newest.file_path = newest_path;
  newest.format = "mcap";
  newest.size_bytes = 2000;
  newest.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {newest});

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(1000, "fault_NEWEST_2000");
  expect_unlinkable(evicted);

  EXPECT_EQ(evicted, std::vector<std::string>{older_path});
  EXPECT_TRUE(listed(evicted, older_path));
  EXPECT_FALSE(listed(evicted, newest_path));
  ASSERT_TRUE(storage_->get_rosbag_file(rec("NEWEST")).has_value());
  // Still over the quota: that is the state the caller warns about.
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 2000u);
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, EvictionSkipsTheKeptRecordingWhereverItSorts) {
  // The kept recording is not always last: rows are ordered by their own timestamps.
  const auto kept_path = (temp_dir_ / "fault_KEPT_1000").string();
  const auto later_path = (temp_dir_ / "fault_LATER_2000").string();
  std::filesystem::create_directories(kept_path);
  std::filesystem::create_directories(later_path);

  ros2_medkit_fault_manager::RosbagFileInfo kept;
  kept.fault_code = "KEPT";
  kept.owner = kOwner;
  kept.file_path = kept_path;
  kept.format = "mcap";
  kept.size_bytes = 900;
  kept.created_at_ns = 1000;
  seed_rosbag_rows(*storage_, {kept});

  ros2_medkit_fault_manager::RosbagFileInfo later;
  later.fault_code = "LATER";
  later.owner = kOwner;
  later.file_path = later_path;
  later.format = "mcap";
  later.size_bytes = 900;
  later.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {later});

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(1000, "fault_KEPT_1000");
  expect_unlinkable(evicted);

  EXPECT_EQ(evicted, std::vector<std::string>{later_path});
  EXPECT_FALSE(listed(evicted, kept_path));
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 900u);
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, ABagPathTakenByARecordingIsNotHandedOutAgain) {
  const std::string base = temp_dir_.string();
  const auto first = RosbagCapture::claim_bag_path(base, "SAME_MS", 1785441426087);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, base + "/fault_SAME_MS_1785441426087");
  // What the writer does next: create the directory. The claim is then released.
  std::filesystem::create_directories(*first);
  std::ofstream(std::filesystem::path(*first) / "data") << "recording";
  RosbagCapture::release_bag_path_claim(*first);

  const auto second = RosbagCapture::claim_bag_path(base, "SAME_MS", 1785441426087);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(*second, base + "/fault_SAME_MS_1785441426088");
  EXPECT_FALSE(std::filesystem::exists(*second));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(*first) / "data"));
  RosbagCapture::release_bag_path_claim(*second);
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, TwoCapturesOpeningOnTheSameMillisecondGetDistinctPaths) {
  // Neither writer has created its directory yet: the claim alone keeps them apart.
  const std::string base = temp_dir_.string();
  const auto first = RosbagCapture::claim_bag_path(base, "RACE", 1785441426087);
  const auto second = RosbagCapture::claim_bag_path(base, "RACE", 1785441426087);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  EXPECT_NE(*first, *second);
  EXPECT_EQ(*second, base + "/fault_RACE_1785441426088");

  RosbagCapture::release_bag_path_claim(*first);
  RosbagCapture::release_bag_path_claim(*second);
  EXPECT_TRUE(std::filesystem::is_empty(temp_dir_)) << "a released claim leaves nothing behind";
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureTest, NoBagPathUnderAnUnusableStorageDirectory) {
  const auto blocked = temp_dir_ / "blocked_storage";
  std::ofstream(blocked) << "not a directory";
  EXPECT_FALSE(RosbagCapture::claim_bag_path(blocked.string(), "ANY", 1785441426087).has_value());
}

// @verifies REQ_INTEROP_088
TEST(RosbagConfigValidationTest, WarnsWhenOneStorageFileMayExceedTheWholeQuota) {
  const auto warns_about_the_quota = [](int64_t max_bag_size_mb, int64_t max_total_storage_mb) {
    ros2_medkit_fault_manager::core::FaultManagerConfig config;
    config.snapshots_rosbag_enabled = true;
    config.snapshots_rosbag_max_bag_size_mb = max_bag_size_mb;
    config.snapshots_rosbag_max_total_storage_mb = max_total_storage_mb;
    const auto notices = config.validate();
    return std::any_of(notices.begin(), notices.end(), [](const auto & notice) {
      return notice.text.find("max_bag_size_mb") != std::string::npos &&
             notice.text.find("max_total_storage_mb") != std::string::npos;
    });
  };
  EXPECT_TRUE(warns_about_the_quota(600, 500));
  EXPECT_FALSE(warns_about_the_quota(500, 500));
  EXPECT_FALSE(warns_about_the_quota(50, 500));
}

// Integration tests (simplified without actual message publishing)

/// Storage whose rosbag row inserts fail, the way a full, read-only or busy
/// SQLite database does at finalize time - that is, after the bag itself has
/// already been created on disk.
class RosbagMetadataFailingStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (changes.insert.empty()) {
      return InMemoryFaultStorage::apply_rosbag_changes(changes);
    }
    ++store_attempts;
    throw std::runtime_error("metadata store unavailable");
  }

  // "No row and no directory" is equally true of a capture that never opened a bag,
  // so every test using this double has to prove the store was actually reached.
  size_t store_attempts = 0;
};

/// Storage whose metadata writes SUCCEED and whose quota sweep then fails, the way
/// a busy or full SQLite database does on the eviction transaction's BEGIN IMMEDIATE.
/// The distinction from the double above is the whole point: by the time the sweep
/// runs, the insert has committed, so the rows of the finished recording are durable
/// and the bag they name must survive the failure.
class RosbagQuotaSweepFailingStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (changes.remove_recordings.empty()) {
      return InMemoryFaultStorage::apply_rosbag_changes(changes);
    }
    ++sweep_attempts;
    throw std::runtime_error("quota sweep unavailable");
  }

  size_t sweep_attempts = 0;
};

/// Storage that throws something that is not a std::exception. The interface promises
/// nothing about what a backend throws, and the finalise is reached from ~RosbagCapture
/// through stop(), where an escape terminates the process.
class RosbagNonStandardThrowStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (changes.insert.empty()) {
      return InMemoryFaultStorage::apply_rosbag_changes(changes);
    }
    ++store_attempts;
    throw 42;  // NOLINT(hicpp-exception-baseclass) - deliberately not a std::exception
  }

  size_t store_attempts = 0;
};

/// Storage counting fault lookups, which is what resolving an entity scope costs.
class RosbagFaultLookupCountingStorage : public InMemoryFaultStorage {
 public:
  std::optional<fd::FaultRecord> get_fault(const FaultId & id) const override {
    ++lookups;
    return InMemoryFaultStorage::get_fault(id);
  }

  bool contains(const FaultId & id) const override {
    ++lookups;
    return InMemoryFaultStorage::contains(id);
  }

  mutable size_t lookups = 0;
};

/// Storage that cannot read faults, as the PostgreSQL backend does while its server is down.
class RosbagFaultLookupFailingStorage : public InMemoryFaultStorage {
 public:
  std::optional<fd::FaultRecord> get_fault(const FaultId & /*id*/) const override {
    ++lookups;
    throw FaultStorage::IgnorableConnectionException("database unreachable");
  }

  mutable size_t lookups = 0;
};

/// Storage whose bag cleanup fails, as the PostgreSQL backend does while its server is down.
class RosbagCleanupFailingStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (changes.remove.empty() && changes.remove_recordings.empty()) {
      return InMemoryFaultStorage::apply_rosbag_changes(changes);
    }
    ++delete_attempts;
    throw FaultStorage::IgnorableConnectionException("database unreachable");
  }

  size_t delete_attempts = 0;
};

/// Storage whose metadata write is slow, standing in for a busy database or a loaded
/// disk. The finalise reaches it after it has released post_fault_timer_mutex_, so it
/// widens - deterministically, and without a hook in production code - the window in
/// which a boundary confirmation has already published its own recording while the
/// outgoing finalise is still running. The delay is far above scheduling jitter, so a
/// span that waited for it shows in duration_sec even under load.
class SlowMetadataStorage : public InMemoryFaultStorage {
 public:
  static constexpr std::chrono::milliseconds kInsertDelay{3000};

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (!changes.insert.empty()) {
      std::this_thread::sleep_for(kInsertDelay);
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }
};

/// Storage whose metadata write blocks until the test releases it, standing in for a
/// disk or a database that is slow while a large recording is stored. It records the
/// bag path it was handed, so the test can look at the directory while the store waits.
class GatedMetadataStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (!changes.insert.empty()) {
      std::unique_lock<std::mutex> lock(gate_mutex);
      bag_path = changes.insert.front().file_path;
      entered = true;
      gate_cv.notify_all();
      gate_cv.wait_for(lock, std::chrono::seconds(30), [this]() {
        return released;
      });
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }

  void release() {
    std::lock_guard<std::mutex> lock(gate_mutex);
    released = true;
    gate_cv.notify_all();
  }

  bool wait_entered(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(gate_mutex);
    return gate_cv.wait_for(lock, timeout, [this]() {
      return entered;
    });
  }

  std::mutex gate_mutex;
  std::condition_variable gate_cv;
  bool entered = false;
  bool released = false;
  std::string bag_path;
};

class RosbagCaptureIntegrationTest : public RosbagCaptureTest {
 protected:
  void spin_for(std::chrono::milliseconds duration) {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < duration) {
      spin_some_once(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  /// Publish on a test topic until the capture has buffered something, so a
  /// confirmation produces a real bag instead of the "buffer empty" no-op.
  void fill_buffer(const std::string & topic) {
    auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);
    std_msgs::msg::String msg;
    msg.data = "payload";
    // The capture subscribes via a 500 ms discovery timer, so publish across
    // several ticks rather than assuming the subscription exists immediately.
    for (int i = 0; i < 40; ++i) {
      pub->publish(msg);
      spin_for(std::chrono::milliseconds(50));
    }
  }

  /// Spin until the post-roll finalises and @p fault_code has its metadata row in @p storage.
  bool wait_for_row(const FaultStorage & storage, const FaultId & fault_code, std::chrono::milliseconds timeout) {
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (storage.get_rosbag_file(fault_code).has_value()) {
        return true;
      }
      spin_for(std::chrono::milliseconds(100));
    }
    return false;
  }

  bool wait_for_row(const FaultId & fault_code, std::chrono::milliseconds timeout) {
    return wait_for_row(*storage_, fault_code, timeout);
  }

  /// Publish on @p pub for @p duration, spinning so the capture receives it.
  void publish_for(const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr & pub,
                   std::chrono::milliseconds duration) {
    std_msgs::msg::String msg;
    msg.data = "payload";
    auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      pub->publish(msg);
      spin_for(std::chrono::milliseconds(25));
    }
  }

  /// A finalised bag's own metadata.yaml. rosbag2 writes it when the writer
  /// closes, so this only says anything after the recording finalised.
  std::string read_bag_metadata(const std::string & bag_path) const {
    std::ifstream file(std::filesystem::path(bag_path) / "metadata.yaml");
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
  }

  /// Messages actually written into @p bag_path, per the bag itself. This is the
  /// only assertion that tells an empty bag from a full one: a row, a non-zero
  /// size and a downloadable payload are all true of a bag with no messages.
  /// -1 when the count is absent. The top-level count sits at two-space indent;
  /// the per-topic ones are deeper, so the prefix is what disambiguates.
  int bag_message_count(const std::string & bag_path) const {
    const std::string key = "\n  message_count:";
    const std::string metadata = read_bag_metadata(bag_path);
    const auto pos = metadata.find(key);
    if (pos == std::string::npos) {
      return -1;
    }
    try {
      return std::stoi(metadata.substr(pos + key.size()));
    } catch (const std::exception &) {
      return -1;
    }
  }

  /// Whether @p topic was written to @p bag_path. A topic reaches the metadata
  /// only when a message was written on it, so this doubles as a content check.
  bool bag_has_topic(const std::string & bag_path, const std::string & topic) const {
    return read_bag_metadata(bag_path).find(topic) != std::string::npos;
  }

  /// A finalised bag's manifest.json, or a null value when it has none.
  nlohmann::json read_manifest(const std::string & bag_path) const {
    std::ifstream file(std::filesystem::path(bag_path) / "manifest.json");
    if (!file.is_open()) {
      return nullptr;
    }
    return nlohmann::json::parse(file, nullptr, false);
  }

  /// Bag directories the capture left under the test storage path.
  size_t count_bag_dirs() const {
    size_t count = 0;
    for (const auto & entry : std::filesystem::directory_iterator(temp_dir_)) {
      if (entry.is_directory() && entry.path().filename().string().rfind("fault_", 0) == 0) {
        ++count;
      }
    }
    return count;
  }

  /// Spin until @p pub has a matched subscription.
  bool wait_for_subscription(const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr & pub,
                             std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (pub->get_subscription_count() > 0) {
        return true;
      }
      spin_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  void store_frame(const FaultId & id, int64_t captured_at_ns) {
    ros2_medkit_fault_manager::FreezeFrameData frame;
    frame.fault_code = id.fault_code;
    frame.owner = id.owner;
    frame.data = R"({"/motor/temp":{"data":91.5}})";
    frame.captured_at_ns = captured_at_ns;
    storage_->store_freeze_frame(frame);
  }

  /// Publish @p data once and spin until the capture has stamped it. Before a
  /// confirmation only the message callback reads @p clock. @p timeout is
  /// unscaled: wait_until scales it.
  bool deliver(const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr & pub, const SteppedWallClock & clock,
               const std::string & data, std::chrono::milliseconds timeout) {
    const uint64_t reads_before = clock.reads();
    std_msgs::msg::String msg;
    msg.data = data;
    pub->publish(msg);
    return medkit_test::wait_until(
        [&]() {
          spin_some_once(node_);
          return clock.reads() > reads_before;
        },
        timeout, std::chrono::milliseconds(2));
  }

  /// Every std_msgs/String payload of a captured topic in the bag of @p row, in bag order.
  /// The capture's own /medkit/* records are left out.
  static std::vector<std::string> bag_strings(const ros2_medkit_fault_manager::RosbagFileInfo & row) {
    rosbag2_storage::StorageOptions options;
    options.uri = row.file_path;
    options.storage_id = row.format;
    rosbag2_cpp::Reader reader;
    reader.open(options, rosbag2_cpp::ConverterOptions{});
    rclcpp::Serialization<std_msgs::msg::String> serialization;
    std::vector<std::string> payloads;
    while (reader.has_next()) {
      const auto bag_msg = reader.read_next();
      const auto & records = RosbagCapture::kRecordTopics;
      if (std::find(records.begin(), records.end(), bag_msg->topic_name) != records.end()) {
        continue;
      }
      const rclcpp::SerializedMessage serialized(*bag_msg->serialized_data);
      std_msgs::msg::String msg;
      serialization.deserialize_message(&serialized, &msg);
      payloads.push_back(msg.data);
    }
    return payloads;
  }

  /// Confirm @p code and return the payloads of its bag, in bag order. Empty if it got no row.
  std::vector<std::string> confirm_and_read(RosbagCapture & capture, const std::string & code) {
    capture.on_fault_confirmed(rec(code));
    EXPECT_TRUE(wait_for_row(rec(code), scaled(std::chrono::milliseconds(10000)))) << code;
    const auto row = storage_->get_rosbag_file(rec(code));
    return row ? bag_strings(*row) : std::vector<std::string>{};
  }
};

TEST_F(RosbagCaptureIntegrationTest, FullFaultLifecycleWithNoMessages) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 0.5;
  rosbag_config.duration_after_sec = 0.2;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  // Start capture
  capture.start();
  EXPECT_TRUE(capture.is_running());

  // Simulate fault lifecycle
  capture.on_fault_prefailed(rec("TEST_FAULT_001"));

  // Let some time pass
  spin_for(std::chrono::milliseconds(100));

  capture.on_fault_confirmed(rec("TEST_FAULT_001"));

  // Wait for post-fault timer
  spin_for(std::chrono::milliseconds(300));

  // Clear the fault
  capture.on_fault_cleared(rec("TEST_FAULT_001"));

  // Stop capture
  capture.stop();
  EXPECT_FALSE(capture.is_running());
}

TEST_F(RosbagCaptureIntegrationTest, AcknowledgingKeepsAHistoryTheOperatorConfiguredToKeep) {
  // auto_cleanup deletes EVERY recording of the fault, so with a cap above one the
  // first acknowledgement wiped the whole trail max_bags_per_fault had just been
  // raised to collect - one default silently cancelling another. Raising the cap is
  // an explicit request to keep a history, so retention governs and acknowledgement
  // leaves the evidence alone.
  InMemoryFaultStorage storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 1.0;
  rosbag_config.duration_after_sec = 0.0;
  rosbag_config.auto_cleanup = true;
  rosbag_config.max_bags_per_fault = 3;

  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &storage, rosbag_config, snapshot_config);
  capture.start();
  fill_buffer("/keep_history_probe");
  // No post-fault window: the row is stored before on_fault_confirmed() returns.
  capture.on_fault_confirmed(rec("KEEPS_HISTORY"));

  ASSERT_FALSE(storage.get_rosbag_files(rec("KEEPS_HISTORY")).empty()) << "nothing was recorded to keep";
  const auto before = storage.get_rosbag_files(rec("KEEPS_HISTORY")).size();

  capture.on_fault_cleared(rec("KEEPS_HISTORY"));

  EXPECT_EQ(storage.get_rosbag_files(rec("KEEPS_HISTORY")).size(), before)
      << "acknowledging the fault destroyed the recordings the cap was raised to keep";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AcknowledgingDuringThePostRollKeepsAConfiguredHistory) {
  // on_fault_cleared already refuses to destroy a configured history, but the
  // post-roll finalize decided separately and looked only at auto_cleanup. An
  // acknowledgement landing while the window was still open therefore wrote no
  // rows and deleted the bag - undoing the decision on_fault_cleared had just
  // made, for the same fault, in the same process.
  InMemoryFaultStorage storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 1.0;
  rosbag_config.duration_after_sec = 0.3;  // still open when the clear lands
  rosbag_config.auto_cleanup = true;
  rosbag_config.max_bags_per_fault = 3;

  rclcpp::Clock clock;
  storage.report_fault_event(FaultId{"ACK_MID_ROLL", "/node"}, fd::ReportKind::kFailed,
                             ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "mid roll", "/node",
                             clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &storage, rosbag_config, snapshot_config);
  capture.start();
  fill_buffer("/ack_mid_roll_probe");
  capture.on_fault_confirmed({"ACK_MID_ROLL", "/node"});

  // The acknowledgement arrives while the post-fault window still runs, so the
  // store reports the fault as CLEARED by the time finalize asks.
  ASSERT_TRUE(storage.clear_fault({"ACK_MID_ROLL", "/node"}));
  capture.on_fault_cleared({"ACK_MID_ROLL", "/node"});

  EXPECT_TRUE(wait_for_row(storage, FaultId{"ACK_MID_ROLL", "/node"}, std::chrono::milliseconds(8000)));
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage.get_rosbag_files({"ACK_MID_ROLL", "/node"}).empty())
      << "the post-roll finalize deleted a history on_fault_cleared had decided to keep";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AcknowledgingStillCleansUpWhenNoHistoryIsConfigured) {
  // The shipped default: one recording per fault means there is no history to
  // protect, so auto_cleanup keeps behaving exactly as it always has.
  InMemoryFaultStorage storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 1.0;
  rosbag_config.duration_after_sec = 0.0;
  rosbag_config.auto_cleanup = true;
  rosbag_config.max_bags_per_fault = 1;

  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &storage, rosbag_config, snapshot_config);
  capture.start();
  fill_buffer("/cleanup_probe");
  capture.on_fault_confirmed(rec("CLEANED_UP"));
  spin_for(std::chrono::milliseconds(300));

  ASSERT_FALSE(storage.get_rosbag_files(rec("CLEANED_UP")).empty());

  capture.on_fault_cleared(rec("CLEANED_UP"));

  EXPECT_TRUE(storage.get_rosbag_files(rec("CLEANED_UP")).empty()) << "auto_cleanup stopped working at the default cap";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, MultipleFaultsHandled) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 0.5;
  rosbag_config.duration_after_sec = 0.1;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();

  // Multiple faults in sequence
  capture.on_fault_prefailed(rec("FAULT_A"));
  spin_for(std::chrono::milliseconds(50));

  capture.on_fault_prefailed(rec("FAULT_B"));
  spin_for(std::chrono::milliseconds(50));

  capture.on_fault_confirmed(rec("FAULT_A"));
  spin_for(std::chrono::milliseconds(50));

  capture.on_fault_confirmed(rec("FAULT_B"));
  spin_for(std::chrono::milliseconds(200));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AForwardWallClockStepKeepsTheBufferedHistory) {
  // A forward wall step of ten windows between buffering and the fault.
  const std::string topic = "/wall_step_forward";
  const auto window = scaled(std::chrono::milliseconds(3000));
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {topic};
  rosbag_config.duration_sec = static_cast<double>(window.count()) / 1000.0;
  rosbag_config.duration_after_sec = 0.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));

  std::vector<std::string> sent;
  for (int i = 0; i < 5; ++i) {
    sent.push_back("before_step_" + std::to_string(i));
    ASSERT_TRUE(deliver(pub, clock, sent.back(), std::chrono::milliseconds(5000)));
  }
  clock.step(window * 10);
  sent.emplace_back("after_step");
  ASSERT_TRUE(deliver(pub, clock, sent.back(), std::chrono::milliseconds(5000)));

  const FaultId id = rec("WALL_STEP_FORWARD");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));
  const auto row = storage_->get_rosbag_file(id);
  capture.stop();
  ASSERT_TRUE(row.has_value());

  EXPECT_EQ(bag_strings(*row), sent) << "the pre-fault history did not survive a forward wall-clock step";
  EXPECT_LT(row->duration_sec, rosbag_config.duration_sec) << "the wall-clock step was counted as history";
}

TEST_F(RosbagCaptureIntegrationTest, AMessageReceivedDuringTheFlushIsInTheBag) {
  // Neither the taken buffer nor the direct writes of the post-fault window have a
  // message received between the two, which is the moment of the fault. The flush here
  // is slower than the window, so the age limit must not drop it either.
  const std::string topic = "/received_during_flush";
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {topic};
  const auto window = scaled(std::chrono::milliseconds(1000));
  rosbag_config.duration_sec = static_cast<double>(window.count()) / 1000.0;
  HookedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  ASSERT_TRUE(deliver(pub, clock, "before_the_flush", std::chrono::milliseconds(5000)));

  std::vector<std::string> sent{"before_the_flush"};
  bool delivered = true;
  clock.at_next_read(
      [&]() {
        const auto start = std::chrono::steady_clock::now();
        while (delivered && std::chrono::steady_clock::now() - start < window * 3 / 2) {
          sent.push_back("during_the_flush_" + std::to_string(sent.size()));
          delivered = deliver(pub, clock, sent.back(), std::chrono::milliseconds(5000));
        }
      },
      kReadsBeforeFlush);
  const FaultId id = rec("DURING_FLUSH");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(delivered);
  ASSERT_GT(sent.size(), 1u);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));
  const auto row = storage_->get_rosbag_file(id);
  capture.stop();
  ASSERT_TRUE(row.has_value());

  EXPECT_EQ(bag_strings(*row), sent);
}

TEST_F(RosbagCaptureIntegrationTest, AnAttachedFaultBringsItsLatchedSamples) {
  // Each node published its latched topic once. The second fault joins the recording of
  // the first one, whose scope left the second topic out.
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  auto node_a = std::make_shared<rclcpp::Node>("latched_source_a");
  auto node_b = std::make_shared<rclcpp::Node>("latched_source_b");
  auto pub_a = node_a->create_publisher<std_msgs::msg::String>("/latched_scope_a", latched_qos);
  auto pub_b = node_b->create_publisher<std_msgs::msg::String>("/latched_scope_b", latched_qos);
  std_msgs::msg::String msg;
  msg.data = "a";
  pub_a->publish(msg);
  msg.data = "b";
  pub_b->publish(msg);

  const FaultId fault_a{"LATCHED_A", "/latched_source_a"};
  const FaultId fault_b{"LATCHED_B", "/latched_source_b"};
  rclcpp::Clock ros_clock;
  for (const auto & id : {fault_a, fault_b}) {
    storage_->report_fault_event(id, fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "latched",
                                 id.owner, ros_clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  }

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_sec = 60.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub_a, scaled(std::chrono::milliseconds(10000))));
  ASSERT_TRUE(wait_for_subscription(pub_b, scaled(std::chrono::milliseconds(10000))));
  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        spin_some_once(node_);
        return clock.reads() >= 2;
      },
      std::chrono::milliseconds(10000)))
      << "the retained samples never arrived";

  capture.on_fault_confirmed(fault_a);
  capture.on_fault_confirmed(fault_b);
  ASSERT_TRUE(wait_for_row(fault_b, scaled(std::chrono::milliseconds(10000))));
  const auto row = storage_->get_rosbag_file(fault_b);
  capture.stop();
  ASSERT_TRUE(row.has_value());
  EXPECT_EQ(bag_strings(*row), (std::vector<std::string>{"a", "b"}));
}

TEST_F(RosbagCaptureIntegrationTest, LatchedSamplesAreInEveryBag) {
  // Two publishers of one transient-local topic, as two static broadcasters on
  // /tf_static, each publish once. The first flush takes both samples out of the ring.
  const std::string latched_topic = "/latched_probe";
  const std::string topic = "/latched_companion";
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  auto left = node_->create_publisher<std_msgs::msg::String>(latched_topic, latched_qos);
  auto right = node_->create_publisher<std_msgs::msg::String>(latched_topic, latched_qos);
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);
  std_msgs::msg::String msg;
  msg.data = "left";
  left->publish(msg);
  msg.data = "right";
  right->publish(msg);

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {latched_topic, topic};
  rosbag_config.duration_sec = 60.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        spin_some_once(node_);
        return clock.reads() >= 2;
      },
      std::chrono::milliseconds(10000)))
      << "the retained samples never arrived";

  const auto record = [&](const std::string & code) {
    auto payloads = confirm_and_read(capture, code);
    // The two publishers are not ordered against each other.
    std::sort(payloads.begin(), payloads.end());
    return payloads;
  };
  const std::vector<std::string> both{"left", "right"};
  EXPECT_EQ(record("LATCHED_IN_THE_RING"), both);
  EXPECT_EQ(record("LATCHED_EMPTY_RING"), both);

  // An hour later they open the bag next to its history, not an hour before it.
  clock.step(std::chrono::hours(1));
  ASSERT_TRUE(deliver(pub, clock, "companion", std::chrono::milliseconds(5000)));
  EXPECT_EQ(record("LATCHED_OUT_OF_THE_RING"), (std::vector<std::string>{"companion", "left", "right"}));
  const auto row = storage_->get_rosbag_file(rec("LATCHED_OUT_OF_THE_RING"));

  // The wall clock goes back inside the history: the samples still open the bag.
  ASSERT_TRUE(deliver(pub, clock, "before_step", std::chrono::milliseconds(5000)));
  clock.step(-std::chrono::seconds(10));
  ASSERT_TRUE(deliver(pub, clock, "after_step", std::chrono::milliseconds(5000)));
  auto stepped = confirm_and_read(capture, "LATCHED_BACKWARD_STEP");
  ASSERT_EQ(stepped.size(), 4u);
  std::sort(stepped.begin(), stepped.begin() + 2);
  EXPECT_EQ((std::vector<std::string>(stepped.begin(), stepped.begin() + 2)), both);
  capture.stop();
  ASSERT_TRUE(row.has_value());
  const auto payloads = bag_strings(*row);
  ASSERT_FALSE(payloads.empty());
  EXPECT_EQ(payloads.back(), "companion");
  const auto metadata = rosbag2_storage::MetadataIo().read_metadata(row->file_path);
  EXPECT_LT(metadata.duration, std::chrono::minutes(1));
}

TEST_F(RosbagCaptureIntegrationTest, RetainedLatchedSamplesHaveNoGaps) {
  // 600 KiB does not fit next to the newest 500 KiB. The older 100 KiB would, but a bag with
  // it and without the one in between shows a state that never was.
  const std::string topic = "/latched_sizes";
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, rclcpp::QoS(1).reliable().transient_local());
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {topic};
  rosbag_config.duration_sec = 60.0;
  rosbag_config.max_buffer_mb = 16;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  const std::vector<size_t> sent{100UL * 1024UL, 600UL * 1024UL, 500UL * 1024UL};
  for (const size_t size : sent) {
    ASSERT_TRUE(deliver(pub, clock, std::string(size, 'x'), std::chrono::milliseconds(10000))) << size;
  }

  const auto recorded_sizes = [&](const std::string & code) {
    std::vector<size_t> sizes;
    for (const auto & payload : confirm_and_read(capture, code)) {
      sizes.push_back(payload.size());
    }
    return sizes;
  };
  // The first bag takes all three out of the ring, the second has the retained ones only.
  EXPECT_EQ(recorded_sizes("LATCHED_SIZES_RING"), sent);
  EXPECT_EQ(recorded_sizes("LATCHED_SIZES_RETAINED"), std::vector<size_t>{sent.back()});
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ABackwardWallClockStepStillPrunesByTheSteadyClock) {
  // Steady timeline, window W: "stale" at 0, "held_*" until 0.6 W, wall step back
  // 60 s, "after_*" until 1.3 W. At the flush "stale" is older than W and the
  // oldest held message, buffered before the step, is 0.7 to 1.0 W old.
  const std::string topic = "/wall_step_backward";
  const auto window = scaled(std::chrono::milliseconds(1000));
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {topic};
  rosbag_config.duration_sec = static_cast<double>(window.count()) / 1000.0;
  rosbag_config.duration_after_sec = 0.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  const auto timeout = std::chrono::milliseconds(5000);

  ASSERT_TRUE(deliver(pub, clock, "stale", timeout));
  const auto stale_at = std::chrono::steady_clock::now();
  int held = 0;
  while (std::chrono::steady_clock::now() - stale_at < window * 6 / 10) {
    ASSERT_TRUE(deliver(pub, clock, "held_" + std::to_string(held++), timeout));
  }
  clock.step(-std::chrono::seconds(60));
  int after = 0;
  while (std::chrono::steady_clock::now() - stale_at < window * 13 / 10) {
    ASSERT_TRUE(deliver(pub, clock, "after_" + std::to_string(after++), timeout));
  }

  const FaultId id = rec("WALL_STEP_BACKWARD");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));
  const auto row = storage_->get_rosbag_file(id);
  capture.stop();
  ASSERT_TRUE(row.has_value());

  const auto payloads = bag_strings(*row);
  EXPECT_EQ(std::count(payloads.begin(), payloads.end(), "stale"), 0)
      << "a message older than the window survived a backward wall-clock step";
  EXPECT_TRUE(std::any_of(payloads.begin(), payloads.end(), [](const std::string & p) {
    return p.rfind("held_", 0) == 0;
  })) << "the history buffered before the step is missing";
  EXPECT_EQ(std::count(payloads.begin(), payloads.end(), "after_" + std::to_string(after - 1)), 1);
  // The recording starts at its oldest message on the steady clock, not at the
  // negative wall-clock difference across the step.
  EXPECT_GE(row->duration_sec, 0.5 * rosbag_config.duration_sec);
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, StoringARecordingDoesNotHoldTheExecutor) {
  // The post-fault timer runs on the executor, the only thread of the fault manager.
  // Hashing every storage file and storing the rows there held every fault manager
  // service and the capture subscriptions for as long as the disk and the store took.
  // The store below waits until it is released, so a store on the executor would hold
  // the spin below for the whole wait.
  GatedMetadataStorage gated;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 0.3;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &gated, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/store_off_executor_probe");
  capture.on_fault_confirmed(rec("STORE_OFF_EXECUTOR"));

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  auto longest_spin = std::chrono::steady_clock::duration::zero();
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    const auto before = std::chrono::steady_clock::now();
    spin_some_once(node_);
    longest_spin = std::max(longest_spin, std::chrono::steady_clock::now() - before);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(5))) << "the recording never reached the store";
  // The timer has fired and the store is waiting now. The executor must still run.
  const auto before = std::chrono::steady_clock::now();
  spin_some_once(node_);
  longest_spin = std::max(longest_spin, std::chrono::steady_clock::now() - before);
  EXPECT_LT(longest_spin, std::chrono::seconds(5)) << "the executor waited on the store";

  // The manifest is written before the row is stored, never after.
  std::string bag_path;
  {
    std::lock_guard<std::mutex> lock(gated.gate_mutex);
    bag_path = gated.bag_path;
  }
  EXPECT_TRUE(read_manifest(bag_path).is_object()) << "the row was being stored before the manifest existed";
  EXPECT_FALSE(gated.get_rosbag_file(rec("STORE_OFF_EXECUTOR")).has_value());

  gated.release();
  capture.wait_for_stored_recordings();
  auto row = gated.get_rosbag_file(rec("STORE_OFF_EXECUTOR"));
  ASSERT_TRUE(row.has_value());
  EXPECT_EQ(row->file_path, bag_path);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AClearWhileTheRowIsStoredTakesTheRowWithIt) {
  // The store worker checks that the fault is not cleared, then inserts its row. A clear
  // landing between the two ran its delete before the insert and left a row, and the
  // bag, for a cleared fault. Here the store holds the insert while the clear arrives:
  // the clear's delete has to wait for the insert, and then takes the row.
  GatedMetadataStorage gated;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 0.3;
  rosbag_config.auto_cleanup = true;
  rosbag_config.max_bags_per_fault = 1;
  rclcpp::Clock clock;
  gated.report_fault_event(FaultId{"CLEARED_IN_STORE", kOwner}, fd::ReportKind::kFailed,
                           ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "store race", kOwner,
                           clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &gated, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/clear_during_store_probe");
  capture.on_fault_confirmed(rec("CLEARED_IN_STORE"));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(5))) << "the recording never reached the store";
  std::string bag_path;
  {
    std::lock_guard<std::mutex> lock(gated.gate_mutex);
    bag_path = gated.bag_path;
  }

  // The worker found the fault not cleared and is inside the insert. The clear marks
  // the fault in the store, then runs the hook, as FaultManagerCore does.
  ASSERT_TRUE(gated.clear_fault(rec("CLEARED_IN_STORE")));
  auto cleared = std::async(std::launch::async, [&capture]() {
    capture.on_fault_cleared(rec("CLEARED_IN_STORE"));
  });
  EXPECT_EQ(cleared.wait_for(std::chrono::milliseconds(500)), std::future_status::timeout)
      << "the clear's delete ran while the row was still being inserted";

  gated.release();
  cleared.get();
  capture.wait_for_stored_recordings();
  EXPECT_TRUE(gated.get_rosbag_files(rec("CLEARED_IN_STORE")).empty()) << "a cleared fault kept its row";
  EXPECT_FALSE(std::filesystem::exists(bag_path)) << "a cleared fault kept its bag";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ClearLeavesTheUnlinkToTheWorker) {
  // The clear runs on the fault manager's executor. Its rows go inside the call; the
  // directory, which can be large, goes on the retention worker.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;  // stored inside on_fault_confirmed()
  auto snapshot_config = create_snapshot_config();
  auto worker =
      std::make_shared<RetentionWorker>(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kThread);
  auto retention =
      std::make_shared<RosbagRetention>(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config, retention, worker);

  // Declared after the capture: a failed assertion destroys it first, which releases the job.
  std::promise<void> unblock;
  worker->post("block", [blocked = unblock.get_future().share()]() {
    blocked.wait();
  });

  capture.start();
  fill_buffer("/clear_on_worker_probe");
  capture.on_fault_confirmed(rec("CLEARED_ON_WORKER"));
  const auto row = storage_->get_rosbag_file(rec("CLEARED_ON_WORKER"));
  ASSERT_TRUE(row.has_value()) << "fill_buffer() buffered nothing, so no recording was stored";

  capture.on_fault_cleared(rec("CLEARED_ON_WORKER"));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("CLEARED_ON_WORKER")).has_value()) << "the clear left its row";
  EXPECT_TRUE(std::filesystem::exists(row->file_path)) << "the clear removed the directory on its own thread";

  unblock.set_value();
  std::promise<void> barrier;
  auto reached = barrier.get_future();
  worker->post("barrier", [&barrier]() {
    barrier.set_value();
  });
  ASSERT_EQ(reached.wait_for(std::chrono::seconds(10)), std::future_status::ready) << "the worker is stuck";
  EXPECT_FALSE(std::filesystem::exists(row->file_path)) << "the worker did not remove the directory";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FaultConfirmedDuringPostRollGetsTheSameBag) {
  // Correlated faults arrive in a burst. The one that confirms while the first
  // fault's post-roll is still running used to be skipped outright and ended up
  // with no black box at all; it must now resolve to the burst's recording.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 1.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_burst_probe");

  capture.on_fault_confirmed(rec("ROOT_CAUSE"));
  capture.on_fault_confirmed(rec("CORRELATED"));

  // Let the post-fault timer fire and finalise the recording.
  spin_for(std::chrono::milliseconds(1600));
  capture.wait_for_stored_recordings();

  auto root = storage_->get_rosbag_file(rec("ROOT_CAUSE"));
  ASSERT_TRUE(root.has_value()) << "the first fault must produce a bag";
  auto correlated = storage_->get_rosbag_file(rec("CORRELATED"));
  ASSERT_TRUE(correlated.has_value()) << "the fault confirmed during the post-roll lost its recording";
  EXPECT_EQ(correlated->file_path, root->file_path);
  EXPECT_TRUE(std::filesystem::exists(root->file_path));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ClearingOneFaultOfABurstKeepsTheSharedBag) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 1.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_burst_cleanup_probe");

  capture.on_fault_confirmed(rec("ROOT_CAUSE"));
  capture.on_fault_confirmed(rec("CORRELATED"));
  spin_for(std::chrono::milliseconds(1600));
  capture.wait_for_stored_recordings();

  auto root = storage_->get_rosbag_file(rec("ROOT_CAUSE"));
  ASSERT_TRUE(root.has_value());
  ASSERT_TRUE(storage_->get_rosbag_file(rec("CORRELATED")).has_value());
  const std::string bag_path = root->file_path;

  // Auto-cleanup of one fault must not pull the bag out from under its sibling.
  capture.on_fault_cleared(rec("CORRELATED"));
  EXPECT_TRUE(std::filesystem::exists(bag_path));
  EXPECT_TRUE(storage_->get_rosbag_file(rec("ROOT_CAUSE")).has_value());

  // The last reference going away does delete it.
  capture.on_fault_cleared(rec("ROOT_CAUSE"));
  EXPECT_FALSE(std::filesystem::exists(bag_path));

  capture.stop();
}

// The bag directory name and the recording id stay keyed by the CODE, so two
// owners confirming one code inside a burst attach to the one in-flight recording -
// and each of them still gets its own rosbag_files row, because the download and the
// acknowledgement are addressed to a record, not to a code.
TEST_F(RosbagCaptureIntegrationTest, TwoOwnersOfOneCodeShareTheBagAndGetARowEach) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 1.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_two_owners_probe");

  const FaultId owner_a{"BURST_CODE", "/owner_a"};
  const FaultId owner_b{"BURST_CODE", "/owner_b"};
  capture.on_fault_confirmed(owner_a);
  capture.on_fault_confirmed(owner_b);  // lands inside A's post-roll, attaches

  ASSERT_TRUE(wait_for_row(owner_b, std::chrono::milliseconds(8000)));

  auto row_a = storage_->get_rosbag_file(owner_a);
  auto row_b = storage_->get_rosbag_file(owner_b);
  ASSERT_TRUE(row_a.has_value());
  ASSERT_TRUE(row_b.has_value());
  EXPECT_EQ(row_a->owner, "/owner_a");
  EXPECT_EQ(row_b->owner, "/owner_b");
  EXPECT_EQ(row_b->file_path, row_a->file_path) << "one recording, one bag";
  EXPECT_EQ(row_b->recording_id, row_a->recording_id);
  EXPECT_EQ(storage_->get_rosbag_files_by_recording(row_a->recording_id).size(), 2u);

  // Acknowledging one owner's record unlinks only that row. The bag survives while
  // the other owner still holds it.
  capture.on_fault_cleared(owner_a);
  EXPECT_FALSE(storage_->get_rosbag_file(owner_a).has_value());
  ASSERT_TRUE(storage_->get_rosbag_file(owner_b).has_value());
  EXPECT_TRUE(std::filesystem::exists(row_a->file_path)) << "the other owner still references the bag";

  capture.on_fault_cleared(owner_b);
  EXPECT_FALSE(storage_->get_rosbag_file(owner_b).has_value());
  EXPECT_FALSE(std::filesystem::exists(row_a->file_path));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FaultClearedDuringPostRollNeverGetsARow) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 1.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_cleared_mid_roll_probe");

  capture.on_fault_confirmed(rec("ROOT_CAUSE"));
  capture.on_fault_confirmed(rec("CORRELATED"));
  // The attached fault clears before the post-roll timer fires. Its row has not
  // been written yet - it must be forgotten, not resurrected at finalize, where
  // a leftover row would pin the shared bag forever.
  capture.on_fault_cleared(rec("CORRELATED"));

  ASSERT_TRUE(wait_for_row(rec("ROOT_CAUSE"), std::chrono::milliseconds(8000)));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("CORRELATED")).has_value())
      << "a fault cleared during the post-roll must not get a row at finalize";

  // With no leftover row the bag belongs to the primary alone: clearing it
  // must unlink the recording.
  auto root = storage_->get_rosbag_file(rec("ROOT_CAUSE"));
  ASSERT_TRUE(root.has_value());
  capture.on_fault_cleared(rec("ROOT_CAUSE"));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("ROOT_CAUSE")).has_value());
  EXPECT_FALSE(std::filesystem::exists(root->file_path));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, PostRollKeepsTheRowWhenTheFaultCannotBeRead) {
  auto failing = std::make_unique<RosbagFaultLookupFailingStorage>();
  auto * failing_storage = failing.get();
  storage_ = std::move(failing);
  // auto_cleanup with one bag per fault: the finalize asks the store whether the fault was cleared.
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_lookup_failure_probe");
  capture.on_fault_confirmed(rec("UNREADABLE"));

  // The post-roll timer runs inside spin_some, so a throw from the finalize ends the test here.
  ASSERT_TRUE(wait_for_row(rec("UNREADABLE"), std::chrono::milliseconds(8000)));
  EXPECT_GT(failing_storage->lookups, 0u) << "the finalize never asked the store";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ClearSurvivesAFailingBagCleanup) {
  RosbagCleanupFailingStorage storage;
  // A row to remove, so the clear reaches the failing removal.
  const auto bag_dir = temp_dir_ / "fault_UNREACHABLE_1000";
  std::filesystem::create_directories(bag_dir);
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "UNREACHABLE";
  row.owner = kOwner;
  row.file_path = bag_dir.string();
  row.format = "mcap";
  row.size_bytes = 1;
  row.created_at_ns = 1000;
  seed_rosbag_rows(storage, {row});
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &storage, rosbag_config, snapshot_config);

  EXPECT_NO_THROW(capture.on_fault_cleared(rec("UNREACHABLE")));
  EXPECT_EQ(storage.delete_attempts, 1u) << "the cleanup never reached the store";
  EXPECT_TRUE(storage.get_rosbag_file(rec("UNREACHABLE")).has_value()) << "the failed removal took the row";
  EXPECT_TRUE(std::filesystem::exists(bag_dir)) << "the failed removal took the directory";
}

TEST_F(RosbagCaptureIntegrationTest, PrimaryClearedDuringPostRollLeavesTheBagToItsAttachedFault) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 1.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_primary_cleared_probe");

  capture.on_fault_confirmed(rec("ROOT_CAUSE"));
  capture.on_fault_confirmed(rec("CORRELATED"));
  // The fault that opened the recording clears mid post-roll; the attached
  // sibling still needs the bag, so the recording finalises for it alone.
  capture.on_fault_cleared(rec("ROOT_CAUSE"));

  ASSERT_TRUE(wait_for_row(rec("CORRELATED"), std::chrono::milliseconds(8000)));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("ROOT_CAUSE")).has_value())
      << "the cleared primary must not get a row at finalize";

  auto correlated = storage_->get_rosbag_file(rec("CORRELATED"));
  ASSERT_TRUE(correlated.has_value());
  EXPECT_TRUE(std::filesystem::exists(correlated->file_path));

  capture.on_fault_cleared(rec("CORRELATED"));
  EXPECT_FALSE(std::filesystem::exists(correlated->file_path));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, BurstFullyClearedDuringPostRollDiscardsTheBag) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 0.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_all_cleared_probe");

  capture.on_fault_confirmed(rec("ROOT_CAUSE"));
  capture.on_fault_confirmed(rec("CORRELATED"));
  capture.on_fault_cleared(rec("CORRELATED"));
  capture.on_fault_cleared(rec("ROOT_CAUSE"));

  // Let the post-roll timer fire with nothing left to register.
  spin_for(std::chrono::milliseconds(1500));
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage_->get_rosbag_file(rec("ROOT_CAUSE")).has_value());
  EXPECT_FALSE(storage_->get_rosbag_file(rec("CORRELATED")).has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "a bag nobody references must not be left on disk";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AttachmentCapDropsFaultsPastIt) {
  // One recording covers the primary plus at most 32 attached faults. Fault 34
  // of a burst is still in the bag's data but gets no row of its own and no
  // separate bag - pinned here so the cap stays a documented contract.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 1.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_cap_probe");

  std::vector<std::string> codes;
  codes.reserve(34);
  for (int i = 0; i < 34; ++i) {
    codes.push_back("BURST_" + std::string(i < 10 ? "0" : "") + std::to_string(i));
  }
  for (const auto & code : codes) {
    capture.on_fault_confirmed(rec(code));
  }

  ASSERT_TRUE(wait_for_row(rec(codes[0]), std::chrono::milliseconds(10000)));

  auto primary = storage_->get_rosbag_file(rec(codes[0]));
  ASSERT_TRUE(primary.has_value());
  for (size_t i = 1; i < 33; ++i) {
    auto row = storage_->get_rosbag_file(rec(codes[i]));
    ASSERT_TRUE(row.has_value()) << codes[i] << " is within the cap and must resolve to the recording";
    EXPECT_EQ(row->file_path, primary->file_path);
  }
  EXPECT_FALSE(storage_->get_rosbag_file(rec(codes[33])).has_value())
      << "fault 34 of the burst is past the cap and is dropped with a WARN";
  EXPECT_EQ(count_bag_dirs(), 1u) << "the dropped fault must not open a second bag";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AttachedFaultTopicsJoinTheEntityScopedRecording) {
  // In entity mode the post-roll writes only the first fault's topics. A fault
  // attaching mid post-roll brings its own entity: its topics must join the
  // capture filter, or its row would serve a bag with none of its data.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 3.0;
  auto snapshot_config = create_snapshot_config();

  // Two source nodes, each owning one topic; entity scope resolves from the
  // faults' reporting_sources against the graph.
  auto node_a = std::make_shared<rclcpp::Node>("scope_source_a");
  auto node_b = std::make_shared<rclcpp::Node>("scope_source_b");
  auto pub_a = node_a->create_publisher<std_msgs::msg::String>("/scope_topic_a", 10);
  auto pub_b = node_b->create_publisher<std_msgs::msg::String>("/scope_topic_b", 10);

  rclcpp::Clock clock;
  storage_->report_fault_event(FaultId{"FAULT_A", "/scope_source_a"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "fault a", "/scope_source_a",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event(FaultId{"FAULT_B", "/scope_source_b"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "fault b", "/scope_source_b",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  // Publish both topics until the capture has them subscribed and buffered.
  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 40; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed({"FAULT_A", "/scope_source_a"});
  capture.on_fault_confirmed({"FAULT_B", "/scope_source_b"});  // lands inside A's post-roll, attaches

  // Keep both topics flowing during the post-roll so the widened filter has
  // B's data to write.
  for (int i = 0; i < 20; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row({"FAULT_B", "/scope_source_b"}, std::chrono::milliseconds(12000)));

  auto row_a = storage_->get_rosbag_file({"FAULT_A", "/scope_source_a"});
  auto row_b = storage_->get_rosbag_file({"FAULT_B", "/scope_source_b"});
  ASSERT_TRUE(row_a.has_value());
  ASSERT_TRUE(row_b.has_value());
  EXPECT_EQ(row_b->file_path, row_a->file_path);

  // metadata.yaml lists every topic written to the bag; B's topic must be there.
  const auto metadata_path = std::filesystem::path(row_b->file_path) / "metadata.yaml";
  ASSERT_TRUE(std::filesystem::exists(metadata_path));
  std::ifstream metadata_file(metadata_path);
  std::stringstream buffer;
  buffer << metadata_file.rdbuf();
  const std::string metadata = buffer.str();
  EXPECT_NE(metadata.find("/scope_topic_a"), std::string::npos);
  EXPECT_NE(metadata.find("/scope_topic_b"), std::string::npos)
      << "the attached fault's entity topics never reached the shared bag";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, StopDuringPostRollFinalisesTheRecording) {
  // Shutting down (or restarting) mid post-roll must not strand the recording:
  // the writer has to close, the bag has to get its metadata row, and the
  // recording state has to clear so the next confirmation opens its own bag
  // instead of attaching to a recording whose timer is already gone.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 30.0;  // long enough that stop() lands mid post-roll
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_stop_probe");

  capture.on_fault_confirmed(rec("BEFORE_STOP"));
  capture.stop();

  auto before = storage_->get_rosbag_file(rec("BEFORE_STOP"));
  ASSERT_TRUE(before.has_value()) << "a post-roll cut short by stop() must still leave a usable bag";

  // Restart and confirm again: the new fault must get its own recording.
  capture.start();
  fill_buffer("/rosbag_stop_probe_2");

  capture.on_fault_confirmed(rec("AFTER_RESTART"));
  capture.stop();

  auto after = storage_->get_rosbag_file(rec("AFTER_RESTART"));
  ASSERT_TRUE(after.has_value()) << "confirmation after restart was swallowed by stale recording state";
  EXPECT_NE(after->file_path, before->file_path);
}

// Boundary behaviour (#574): a fault confirming right AFTER the previous
// post-roll finalised finds the ring buffer empty by construction (the flush
// drained it and the post-roll diverted everything published since). It must
// still get a black box: a post-fault-only bag recorded over its own
// duration_after_sec window. The tests set duration_sec/duration_after_sec
// explicitly (2.0/0.5, the issue's configuration) instead of inheriting
// fixture defaults.

TEST_F(RosbagCaptureIntegrationTest, ConfirmRightAfterFinalizeGetsAPostFaultOnlyBag) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  // fill_buffer destroys its publisher on return, so nothing refills the
  // buffer after the flush - the boundary state is reached deterministically.
  fill_buffer("/rosbag_boundary_probe");

  capture.on_fault_confirmed(rec("BOUNDARY_A"));
  ASSERT_TRUE(wait_for_row(rec("BOUNDARY_A"), std::chrono::milliseconds(8000)));

  // A's flush drained the deque, its post-roll diverted direct writes, and no
  // publisher exists any more: the buffer is empty. Confirming now used to be
  // a warn-and-return no-op that left the fault with no recording at all.
  capture.on_fault_confirmed(rec("BOUNDARY_B"));

  ASSERT_TRUE(wait_for_row(rec("BOUNDARY_B"), std::chrono::milliseconds(8000)))
      << "a fault confirmed right after the previous post-roll finalised must get a post-fault-only bag";
  auto row_a = storage_->get_rosbag_file(rec("BOUNDARY_A"));
  auto row_b = storage_->get_rosbag_file(rec("BOUNDARY_B"));
  ASSERT_TRUE(row_a.has_value());
  ASSERT_TRUE(row_b.has_value());
  EXPECT_NE(row_b->file_path, row_a->file_path) << "the boundary fault opens its own recording, not the closed one";
  EXPECT_TRUE(std::filesystem::exists(row_b->file_path));

  // duration_sec honesty: the post-only recording spans ~duration_after_sec
  // (0.5s window + executor lag), never the configured pre+post (2.5s).
  EXPECT_GE(row_b->duration_sec, 0.4);
  EXPECT_LE(row_b->duration_sec, 2.0) << "post-fault-only duration must reflect actual content, not config pre+post";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, BurstFaultAttachesToThePostFaultOnlyRecording) {
  // The post-fault-only recording enters the same post-roll state machine as a
  // full one, so a further fault of the burst confirming inside its window
  // attaches to it instead of being dropped or opening a third bag.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_boundary_attach_probe");

  capture.on_fault_confirmed(rec("BOUNDARY_A"));
  ASSERT_TRUE(wait_for_row(rec("BOUNDARY_A"), std::chrono::milliseconds(8000)));

  capture.on_fault_confirmed(rec("BOUNDARY_B"));  // empty buffer -> post-fault-only recording
  capture.on_fault_confirmed(rec("BOUNDARY_C"));  // lands inside B's post-roll -> attaches

  ASSERT_TRUE(wait_for_row(rec("BOUNDARY_B"), std::chrono::milliseconds(8000)));
  auto row_b = storage_->get_rosbag_file(rec("BOUNDARY_B"));
  auto row_c = storage_->get_rosbag_file(rec("BOUNDARY_C"));
  ASSERT_TRUE(row_b.has_value());
  ASSERT_TRUE(row_c.has_value()) << "a burst fault confirming inside the post-fault-only window lost its attachment";
  EXPECT_EQ(row_c->file_path, row_b->file_path);

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, EmptyBufferWithNoPostFaultWindowGetsNoBag) {
  // With duration_after_sec: 0 there is no post-fault window, so an empty
  // buffer leaves nothing to record. Pinned: warn-and-return - no bag
  // directory, no metadata row, no crash.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  // No publisher at all: the buffer is empty at confirmation.
  capture.on_fault_confirmed(rec("NO_WINDOW"));
  spin_for(std::chrono::milliseconds(300));

  EXPECT_FALSE(storage_->get_rosbag_file(rec("NO_WINDOW")).has_value());
  EXPECT_EQ(count_bag_dirs(), 0u);

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FullBagDurationReflectsActualContentNotConfiguredWindow) {
  // The configured pre-fault window (10s) is far larger than the ~2s of data
  // actually buffered. The stored duration_sec must report the real recorded
  // span, not the configured duration_sec + duration_after_sec (10.5s).
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 0.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_duration_probe");

  capture.on_fault_confirmed(rec("SHORT_CONTENT"));
  ASSERT_TRUE(wait_for_row(rec("SHORT_CONTENT"), std::chrono::milliseconds(8000)));

  auto row = storage_->get_rosbag_file(rec("SHORT_CONTENT"));
  ASSERT_TRUE(row.has_value());
  EXPECT_GT(row->duration_sec, 0.0);
  EXPECT_LE(row->duration_sec, 5.0) << "duration_sec must reflect the ~2.5s actually recorded, not config pre+post";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ImmediateFinalizeDurationReflectsActualContent) {
  // Same honesty check for the duration_after_sec == 0 path, which finalises
  // the bag synchronously inside on_fault_confirmed().
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 10.0;
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/rosbag_immediate_duration_probe");

  capture.on_fault_confirmed(rec("IMMEDIATE_CONTENT"));

  auto row = storage_->get_rosbag_file(rec("IMMEDIATE_CONTENT"));
  ASSERT_TRUE(row.has_value());
  EXPECT_GT(row->duration_sec, 0.0);
  EXPECT_LE(row->duration_sec, 5.0) << "duration_sec must reflect the ~2s actually buffered, not config duration_sec";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, WriterOpenFailureNeverOpensAPostRollAndRecovers) {
  // A real filesystem failure: a regular FILE where the storage directory is
  // expected makes create_directories/Writer::open fail for any user. Both the
  // buffered flush and the empty-buffer boundary path must degrade to a warn
  // with no metadata row and no post-roll, and the state machine must serve
  // the next fault normally once the path works again.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.5;
  const auto blocked = temp_dir_ / "blocked_storage";
  {
    std::ofstream f(blocked);
    f << "not a directory";
  }
  rosbag_config.storage_path = blocked.string();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();

  // Empty buffer + broken path: the post-fault-only writer open fails. Never
  // open a post-roll after an I/O failure. This runs before anything is
  // published, because a failed buffered flush puts its messages back and the
  // buffer would no longer be empty.
  capture.on_fault_confirmed(rec("IO_FAIL_EMPTY"));
  // Wait past duration_after_sec: a wrongly-opened post-roll would finalise
  // and store a row for the fault.
  spin_for(std::chrono::milliseconds(900));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("IO_FAIL_EMPTY")).has_value());

  // Buffered flush hits the I/O error.
  fill_buffer("/rosbag_io_error_probe");
  capture.on_fault_confirmed(rec("IO_FAIL_FULL"));
  spin_for(std::chrono::milliseconds(900));
  EXPECT_FALSE(storage_->get_rosbag_file(rec("IO_FAIL_FULL")).has_value());

  // Repair the path (now a directory) - later faults must capture normally.
  std::filesystem::remove(blocked);
  std::filesystem::create_directories(blocked);
  fill_buffer("/rosbag_io_error_probe_2");
  capture.on_fault_confirmed(rec("IO_RECOVERED"));
  ASSERT_TRUE(wait_for_row(rec("IO_RECOVERED"), std::chrono::milliseconds(8000)))
      << "an earlier I/O failure must not corrupt the state machine for a fault with a working path";
  EXPECT_TRUE(std::filesystem::exists(storage_->get_rosbag_file(rec("IO_RECOVERED"))->file_path));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ZeroMessagePostFaultOnlyBagFinalizesCleanlyOnBothFormats) {
  // A post-fault-only recording on a quiet system closes with zero messages.
  // It must finalise cleanly on BOTH storage backends: metadata row stored,
  // bag directory with metadata.yaml, and the inner data file the gateway's
  // bulk-data download resolves (a .db3/.mcap next to it).
  for (const std::string format : {"sqlite3", "mcap"}) {
    auto rosbag_config = create_rosbag_config();
    rosbag_config.duration_sec = 2.0;
    rosbag_config.duration_after_sec = 0.5;
    rosbag_config.format = format;
    // A topic only this test knows, so traffic from the rest of the ROS domain cannot reach the bag.
    rosbag_config.topics = "/zero_message_post_fault_probe";
    auto snapshot_config = create_snapshot_config();
    // The probe topic never publishes. Traffic on another topic must stay out of the bag. Both
    // publishers exist before the capture, which subscribes to the topics it finds on construction.
    auto probe_pub = node_->create_publisher<std_msgs::msg::String>(rosbag_config.topics, 10);
    const std::string unrelated_topic = "/zero_message_unrelated_traffic";
    auto unrelated_pub = node_->create_publisher<std_msgs::msg::String>(unrelated_topic, 10);
    RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

    capture.start();
    medkit_test::wait_until(
        [&]() {
          return node_->count_subscribers(rosbag_config.topics) >= 1;
        },
        std::chrono::seconds(10), std::chrono::milliseconds(20));
    ASSERT_GE(node_->count_subscribers(rosbag_config.topics), 1u) << "the capture never subscribed to its topic";
    ASSERT_EQ(node_->count_subscribers(unrelated_topic), 0u) << "the capture subscribed to a topic it was not given";

    std::atomic<bool> stop_traffic{false};
    std::thread traffic([&]() {
      std_msgs::msg::String msg;
      msg.data = "unrelated";
      while (!stop_traffic.load()) {
        unrelated_pub->publish(msg);
        // nosemgrep: medkit-test-sleep-cpp -- paces the unrelated publisher, not a wait
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });
    const std::string fault_code = "ZERO_MSG_" + format;
    capture.on_fault_confirmed(rec(fault_code));

    const bool finalised = wait_for_row(rec(fault_code), std::chrono::milliseconds(8000));
    stop_traffic.store(true);
    traffic.join();
    ASSERT_TRUE(finalised) << "zero-message post-fault-only bag did not finalise on " << format;
    auto row = storage_->get_rosbag_file(rec(fault_code));
    ASSERT_TRUE(row.has_value());
    EXPECT_EQ(row->format, format);
    ASSERT_TRUE(std::filesystem::is_directory(row->file_path));
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(row->file_path) / "metadata.yaml"));
    bool inner_data_file = false;
    for (const auto & entry : std::filesystem::directory_iterator(row->file_path)) {
      const auto ext = entry.path().extension().string();
      if (ext == ".db3" || ext == ".mcap") {
        inner_data_file = true;
      }
    }
    EXPECT_TRUE(inner_data_file) << "no finalized storage file inside the zero-message bag on " << format;
    // Empty of data: its only messages are the /medkit/config record, the
    // /medkit/freeze_frame confirmation record and the /medkit/topology snapshots
    // at confirm and at window end. Topics are "all", so a publisher left in the
    // domain could add a message: the failure names the topics.
    EXPECT_EQ(bag_message_count(row->file_path), 4)
        << "this bag is supposed to be the empty one on " << format << "; metadata:\n"
        << read_bag_metadata(row->file_path);

    // The row reports the span the RECORDING was open, not a span of content: a
    // window during which nothing was published is still a window that was
    // covered, and that is the more useful statement than a bare 0.0 which would
    // be indistinguishable from a broken artifact.
    EXPECT_GE(row->duration_sec, 0.4) << "a quiet post-fault window still reports the seconds it covered";
    EXPECT_LE(row->duration_sec, 2.0);

    capture.stop();
  }
}

TEST_F(RosbagCaptureIntegrationTest, PostFaultOnlyBagContainsThePostFaultWindow) {
  // The promise of the whole slice: the boundary fault's bag holds the
  // post-failure data. A row, a distinct path, a non-zero size and a downloadable
  // payload are all equally true of a bag with no messages in it - the test right
  // above proves such a bag is produced and served - so the only assertion that
  // means anything reads the bag and looks for the window's messages.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 1.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  const std::string topic = "/rosbag_boundary_content_probe";
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);

  capture.start();
  // Pre-fault history for A, then silence: nothing may refill the buffer between
  // A's finalise and B's flush, or B is not the boundary case at all.
  publish_for(pub, std::chrono::milliseconds(2000));

  capture.on_fault_confirmed(rec("CONTENT_A"));
  ASSERT_TRUE(wait_for_row(rec("CONTENT_A"), std::chrono::milliseconds(10000)));

  capture.on_fault_confirmed(rec("CONTENT_B"));
  // on_fault_confirmed armed B's window before returning, so everything published
  // from here lands inside it and has to reach B's bag.
  publish_for(pub, std::chrono::milliseconds(1000));

  ASSERT_TRUE(wait_for_row(rec("CONTENT_B"), std::chrono::milliseconds(10000)));
  auto row_b = storage_->get_rosbag_file(rec("CONTENT_B"));
  ASSERT_TRUE(row_b.has_value());
  EXPECT_TRUE(bag_has_topic(row_b->file_path, topic))
      << "the post-fault-only bag never recorded the topic - an empty black box is the failure #574 is about";
  EXPECT_GT(bag_message_count(row_b->file_path), 0) << "the post-fault-only bag finalised empty";

  capture.stop();
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, SubscribesToARelativeTopicName) {
  node_ = std::make_shared<rclcpp::Node>("test_rosbag_capture_node", "/robot");
  auto pub = node_->create_publisher<std_msgs::msg::String>("/robot/relative_probe", 10);

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {"relative_probe"};
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (node_->count_subscribers("/robot/relative_probe") == 0 && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(100));
  }
  EXPECT_EQ(node_->count_subscribers("/robot/relative_probe"), 1u)
      << "the rosbag capture never subscribed to a relative topic name that is on the graph";

  capture.stop();
}

// With a swap rule, a name remapped twice lands back on the topic it started from.
// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, SubscribesToARemappedTopicNameOnce) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_rosbag_capture_node",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "/config_a:=/config_b", "-r", "/config_b:=/config_a", "-r",
                                       "/list_a:=/list_b", "-r", "/list_b:=/list_a", "-r", "/include_a:=/include_b",
                                       "-r", "/include_b:=/include_a"}));
  auto pub_node = std::make_shared<rclcpp::Node>("swap_publisher");

  // Each way a topic name is configured: the snapshot config, the topic list, include_topics.
  struct Source {
    std::string topics;
    std::string configured;
    std::string remapped;
  };
  for (const Source & source : {Source{"config", "/config_a", "/config_b"}, Source{"/list_a", "/list_a", "/list_b"},
                                Source{"explicit", "/include_a", "/include_b"}}) {
    SCOPED_TRACE(source.topics);
    auto pub = pub_node->create_publisher<std_msgs::msg::String>(source.remapped, 10);

    auto rosbag_config = create_rosbag_config();
    rosbag_config.topics = source.topics;
    auto snapshot_config = create_snapshot_config();
    if (source.topics == "config") {
      snapshot_config.default_topics = {source.configured};
    } else if (source.topics == "explicit") {
      rosbag_config.include_topics = {source.configured};
    }
    RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
    capture.start();

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (pub_node->count_subscribers(source.remapped) == 0 && std::chrono::steady_clock::now() < deadline) {
      spin_for(std::chrono::milliseconds(100));
    }
    EXPECT_EQ(pub_node->count_subscribers(source.remapped), 1u) << "nothing subscribed to the topic the name remaps to";
    EXPECT_EQ(pub_node->count_subscribers(source.configured), 0u) << "the configured name was remapped twice";

    capture.stop();
  }
}

// In a broad mode the graph lists /broad_b, and the configured /broad_a resolves to
// it too: the configured name has to win, or /broad_b is remapped back to /broad_a.
// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, AnIncludedNameWinsOverTheGraphNameItResolvesTo) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_rosbag_capture_node",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "/broad_a:=/broad_b", "-r", "/broad_b:=/broad_a"}));
  auto pub_node = std::make_shared<rclcpp::Node>("broad_publisher");
  auto pub = pub_node->create_publisher<std_msgs::msg::String>("/broad_b", 10);
  const auto listed = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (node_->get_topic_names_and_types().count("/broad_b") == 0 && std::chrono::steady_clock::now() < listed) {
    spin_for(std::chrono::milliseconds(50));
  }
  ASSERT_EQ(node_->get_topic_names_and_types().count("/broad_b"), 1u);

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "all";
  rosbag_config.include_topics = {"/broad_a"};
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub_node->count_subscribers("/broad_b") == 0 && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(100));
  }
  EXPECT_EQ(pub_node->count_subscribers("/broad_b"), 1u) << "/broad_a remaps to /broad_b, but nothing subscribed there";
  EXPECT_EQ(pub_node->count_subscribers("/broad_a"), 0u) << "the graph name won and was remapped";

  capture.stop();
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, ExcludesARelativeTopicName) {
  node_ = std::make_shared<rclcpp::Node>("test_rosbag_capture_node", "/robot");
  auto pub_node = std::make_shared<rclcpp::Node>("exclude_publisher");
  auto keep = pub_node->create_publisher<std_msgs::msg::String>("/robot/exclude_keep", 10);
  auto drop = pub_node->create_publisher<std_msgs::msg::String>("/robot/exclude_drop", 10);
  const auto listed = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while ((node_->get_topic_names_and_types().count("/robot/exclude_keep") == 0 ||
          node_->get_topic_names_and_types().count("/robot/exclude_drop") == 0) &&
         std::chrono::steady_clock::now() < listed) {
    spin_for(std::chrono::milliseconds(50));
  }
  ASSERT_EQ(node_->get_topic_names_and_types().count("/robot/exclude_keep"), 1u);
  ASSERT_EQ(node_->get_topic_names_and_types().count("/robot/exclude_drop"), 1u);

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "all";
  rosbag_config.exclude_topics = {"exclude_drop"};
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub_node->count_subscribers("/robot/exclude_keep") == 0 && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(100));
  }
  ASSERT_EQ(pub_node->count_subscribers("/robot/exclude_keep"), 1u);
  EXPECT_EQ(pub_node->count_subscribers("/robot/exclude_drop"), 0u) << "a relative exclude_topics entry was ignored";

  capture.stop();
}

// The discovery timer subscribes a topic that appears after start(), with the same name.
// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, SubscribesToALateRemappedTopicNameOnce) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_rosbag_capture_node",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "/late_a:=/late_b", "-r", "/late_b:=/late_a"}));

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {"/late_a"};
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  spin_for(std::chrono::milliseconds(200));

  auto pub_node = std::make_shared<rclcpp::Node>("late_publisher");
  auto pub = pub_node->create_publisher<std_msgs::msg::String>("/late_b", 10);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub_node->count_subscribers("/late_b") == 0 && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(100));
  }
  EXPECT_EQ(pub_node->count_subscribers("/late_b"), 1u) << "/late_a remaps to /late_b, but nothing subscribed there";
  EXPECT_EQ(pub_node->count_subscribers("/late_a"), 0u) << "the configured name was remapped twice";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, EntityScopedPostFaultOnlyBagCarriesOnlyTheFaultingNodesTopics) {
  // "entity" is the DEFAULT topic mode, and every other test of the boundary path
  // runs in a manual mode, so the scoping half of it was never driven. A
  // post-fault-only recording resolves its scope like any other: the faulting
  // node's topic belongs in the bag and the unrelated one being recorded does not.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 1.5;
  auto snapshot_config = create_snapshot_config();

  auto node_a = std::make_shared<rclcpp::Node>("boundary_scope_source_a");
  auto node_b = std::make_shared<rclcpp::Node>("boundary_scope_source_b");
  auto pub_a = node_a->create_publisher<std_msgs::msg::String>("/boundary_scope_a", 10);
  auto pub_b = node_b->create_publisher<std_msgs::msg::String>("/boundary_scope_b", 10);

  rclcpp::Clock clock;
  storage_->report_fault_event(FaultId{"SCOPED_A", "/boundary_scope_source_a"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "scoped a", "/boundary_scope_source_a",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event(FaultId{"SCOPED_B", "/boundary_scope_source_b"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "scoped b", "/boundary_scope_source_b",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 40; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed({"SCOPED_A", "/boundary_scope_source_a"});
  ASSERT_TRUE(wait_for_row({"SCOPED_A", "/boundary_scope_source_a"}, std::chrono::milliseconds(12000)));

  // Nothing was published since A's flush drained the buffer: B is the boundary.
  capture.on_fault_confirmed({"SCOPED_B", "/boundary_scope_source_b"});
  for (int i = 0; i < 20; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row({"SCOPED_B", "/boundary_scope_source_b"}, std::chrono::milliseconds(12000)));
  auto row_b = storage_->get_rosbag_file({"SCOPED_B", "/boundary_scope_source_b"});
  ASSERT_TRUE(row_b.has_value());
  EXPECT_GT(bag_message_count(row_b->file_path), 0) << "the entity-scoped post-fault-only bag finalised empty";
  EXPECT_TRUE(bag_has_topic(row_b->file_path, "/boundary_scope_b"))
      << "the post-fault-only bag is missing the faulting node's own topic";
  EXPECT_FALSE(bag_has_topic(row_b->file_path, "/boundary_scope_a"))
      << "the entity filter is not applied to a post-fault-only recording";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ABoundaryRecordingKeepsItsScopeWhileTheOldFinaliseRuns) {
  // The two tests above cover the race and the entity filter separately, and neither
  // can see this: the race one runs in "all", where the filter is empty throughout,
  // and the scoping one drives everything from one thread, so A's finalise is over
  // before B confirms. Overlapped, in the default topics mode, the outgoing finalise
  // still has the bag close, the size walk and the metadata write ahead of it when B
  // resolves its own scope - and an emptied filter means "write everything", so B's
  // bag would quietly become a whole-graph capture.
  //
  // SlowMetadataStorage widens that window on purpose; without it the interleaving is
  // real but rare, and a test that only sometimes reproduces it is not a test.
  storage_ = std::make_unique<SlowMetadataStorage>();

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.5;
  auto snapshot_config = create_snapshot_config();

  auto node_a = std::make_shared<rclcpp::Node>("scope_race_source_a");
  auto node_b = std::make_shared<rclcpp::Node>("scope_race_source_b");
  auto pub_a = node_a->create_publisher<std_msgs::msg::String>("/scope_race_a", 10);
  auto pub_b = node_b->create_publisher<std_msgs::msg::String>("/scope_race_b", 10);

  rclcpp::Clock clock;
  storage_->report_fault_event(FaultId{"SCOPE_RACE_A", "/scope_race_source_a"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "scope race a", "/scope_race_source_a",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event(FaultId{"SCOPE_RACE_B", "/scope_race_source_b"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "scope race b", "/scope_race_source_b",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 40; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed({"SCOPE_RACE_A", "/scope_race_source_a"});

  // The racer is the capture pool and this thread is the executor, the production
  // shape. Only the racer ever confirms B, so no two threads call on_fault_confirmed
  // for the same fault, as the contract requires. Its calls attach while A records
  // and the first one after the guard drops takes the boundary path. It stops there:
  // a later call would open another recording of B once the boundary one closes, and
  // that one starts from whatever the buffer holds, so it is not the bag under test.
  std::atomic<bool> stop_racer{false};
  const auto boundary_bag_opened = [this]() {
    for (const auto & entry : std::filesystem::directory_iterator(temp_dir_)) {
      if (entry.path().filename().string().rfind("fault_SCOPE_RACE_B_", 0) == 0) {
        return true;
      }
    }
    return false;
  };
  std::thread racer([&capture, &stop_racer, &boundary_bag_opened]() {
    while (!stop_racer.load()) {
      capture.on_fault_confirmed({"SCOPE_RACE_B", "/scope_race_source_b"});
      if (boundary_bag_opened()) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });

  // Keep both topics publishing across B's whole window, so its post-roll write path
  // decides on every message whether the scope still holds.
  for (int i = 0; i < 30; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }
  stop_racer.store(true);
  racer.join();
  for (int i = 0; i < 20; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  // A's recording also holds a row for B, which attached to it. The row under test is B's own
  // bag, stored after A's slow insert and then its own.
  const auto own_bag = [](const auto & row) {
    return row.has_value() &&
           std::filesystem::path(row->file_path).filename().string().rfind("fault_SCOPE_RACE_B_", 0) == 0;
  };
  const auto deadline = std::chrono::steady_clock::now() +
                        scaled(std::chrono::milliseconds(12000) + 2 * SlowMetadataStorage::kInsertDelay);
  auto row_b = storage_->get_rosbag_file(FaultId{"SCOPE_RACE_B", "/scope_race_source_b"});
  while (!own_bag(row_b) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(100));
    row_b = storage_->get_rosbag_file(FaultId{"SCOPE_RACE_B", "/scope_race_source_b"});
  }
  ASSERT_TRUE(own_bag(row_b)) << "the row of B's own recording was never stored";
  size_t b_recordings = 0;
  for (const auto & entry : std::filesystem::directory_iterator(temp_dir_)) {
    if (entry.path().filename().string().rfind("fault_SCOPE_RACE_B_", 0) == 0) {
      ++b_recordings;
    }
  }
  ASSERT_EQ(b_recordings, 1u) << "the row under test may not be B's boundary recording";
  ASSERT_GT(bag_message_count(row_b->file_path), 0) << "B's recording finalised empty, so its scope was never tested";
  EXPECT_TRUE(bag_has_topic(row_b->file_path, "/scope_race_b")) << "B's bag is missing its own faulting node's topic";
  EXPECT_FALSE(bag_has_topic(row_b->file_path, "/scope_race_a"))
      << "the finalise of the previous recording cleared B's entity filter, and B recorded everything";

  // design/index.rst, "Honest durations": the span ends at the handover, so it never covers A's slow store.
  // The bag close takes milliseconds here and is not pinned.
  const double half_delay_sec = std::chrono::duration<double>(SlowMetadataStorage::kInsertDelay).count() / 2;
  EXPECT_LT(row_b->duration_sec, rosbag_config.duration_after_sec + half_delay_sec)
      << "duration_sec includes finalisation work rather than the span the recording was open";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, BoundaryConfirmationRacingAFinaliseKeepsItsOwnWriter) {
  // Confirmations run on the capture pool, the post-fault timer on the executor,
  // and the node-level rosbag mutex orders confirmations only against each other -
  // so a confirmation can land exactly where a finalise has already cleared the
  // recording guard but not yet let go of the writer. Here the racer thread is the
  // pool and the main thread (which spins) is the executor, which is the real
  // production shape; only one thread ever calls on_fault_confirmed, as the
  // contract requires. If the writer were to change hands outside the guard's
  // lock, the finalise would destroy the writer this confirmation just installed
  // and the new recording would write through a null pointer.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  const std::string topic = "/rosbag_race_probe";
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic, 10);

  capture.start();
  publish_for(pub, std::chrono::milliseconds(1500));
  capture.on_fault_confirmed(rec("RACE_A"));

  // Hammer the boundary for the whole of A's window: every call while A records
  // attaches and returns, and the first one after the guard drops takes the
  // boundary path - the instant A's finalise is still in flight.
  std::atomic<bool> stop_racer{false};
  std::thread racer([&capture, &stop_racer]() {
    while (!stop_racer.load()) {
      capture.on_fault_confirmed(rec("RACE_B"));
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });

  publish_for(pub, std::chrono::milliseconds(1200));
  stop_racer.store(true);
  racer.join();
  publish_for(pub, std::chrono::milliseconds(600));

  ASSERT_TRUE(wait_for_row(rec("RACE_B"), std::chrono::milliseconds(12000)));
  auto row_b = storage_->get_rosbag_file(rec("RACE_B"));
  ASSERT_TRUE(row_b.has_value());
  EXPECT_GT(bag_message_count(row_b->file_path), 0)
      << "the boundary recording finalised empty - its writer was taken by the finalise it raced";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AttachmentCapAppliesToAPostFaultOnlyRecording) {
  // The design doc claims a post-only recording is the ordinary state machine, so
  // drive the one guard that engages only at scale - the 32-attachment cap - on a
  // recording opened at the boundary rather than from a flush.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 2.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  // No publisher at all, so the primary confirmation hits the empty buffer.
  std::vector<std::string> codes;
  codes.reserve(34);
  for (int i = 0; i < 34; ++i) {
    codes.push_back("POSTONLY_BURST_" + std::string(i < 10 ? "0" : "") + std::to_string(i));
  }
  for (const auto & code : codes) {
    capture.on_fault_confirmed(rec(code));
  }

  ASSERT_TRUE(wait_for_row(rec(codes[0]), std::chrono::milliseconds(12000)));
  auto primary = storage_->get_rosbag_file(rec(codes[0]));
  ASSERT_TRUE(primary.has_value());
  for (size_t i = 1; i < 33; ++i) {
    auto row = storage_->get_rosbag_file(rec(codes[i]));
    ASSERT_TRUE(row.has_value()) << codes[i] << " is within the cap and must resolve to the recording";
    EXPECT_EQ(row->file_path, primary->file_path);
  }
  EXPECT_FALSE(storage_->get_rosbag_file(rec(codes[33])).has_value())
      << "fault 34 of the burst is past the cap and is dropped with a WARN";
  EXPECT_EQ(count_bag_dirs(), 1u) << "the dropped fault must not open a second bag";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, BoundaryFaultClearedDuringItsOwnWindowDiscardsTheBag) {
  // auto_cleanup on the new path: the only fault a post-only recording covers
  // clears while its window still runs, so nothing references the bag and it has
  // to go the way a full recording's would.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 1.5;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  capture.on_fault_confirmed(rec("CLEARED_BOUNDARY"));  // empty buffer -> post-fault-only
  spin_for(std::chrono::milliseconds(200));
  capture.on_fault_cleared(rec("CLEARED_BOUNDARY"));
  spin_for(std::chrono::milliseconds(2000));  // past the window, finalise ran
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage_->get_rosbag_file(rec("CLEARED_BOUNDARY")).has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "the bag of a fault cleared inside its own window must be discarded";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, MetadataStoreFailureDiscardsTheBagInsteadOfOrphaningIt) {
  // If the row cannot be written, nothing can ever reach the bag: retrieval goes
  // through the rows and quota accounting enumerates rows, so a kept directory
  // would occupy disk that nothing can find and nothing can evict.
  RosbagMetadataFailingStorage failing_storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.3;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &failing_storage, rosbag_config, snapshot_config);

  capture.start();
  capture.on_fault_confirmed(rec("STORE_FAILS"));  // empty buffer -> post-fault-only
  spin_for(std::chrono::milliseconds(1200));       // past the window, finalise ran
  capture.wait_for_stored_recordings();

  ASSERT_GT(failing_storage.store_attempts, 0u)
      << "the recording never reached the metadata store, so no row and no directory prove nothing";
  EXPECT_FALSE(failing_storage.get_rosbag_file(rec("STORE_FAILS")).has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "a bag that no row can reference must not be left on disk";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFailingQuotaSweepKeepsTheBagItJustStored) {
  // The mirror image of the test above, and the case its double cannot reach. The
  // sweep runs AFTER the insert has committed, so a failure there says
  // nothing about this recording. Discarding the bag then strands the rows just
  // written: unreadable for good, because retrieval goes through the rows, and
  // still charged against max_total_storage_mb, which sums rows - the very pressure
  // that made the sweep run.
  RosbagQuotaSweepFailingStorage sweep_failing_storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.3;
  // The bottom endpoint of the documented range. Any stored bag is over a zero
  // quota, so the sweep always reaches its delete and always throws - no reliance on
  // how large the bags happen to be.
  rosbag_config.max_total_storage_mb = 0;
  auto snapshot_config = create_snapshot_config();
  // The recording just stored is never swept, so the sweep needs an older one to
  // reach its delete.
  ros2_medkit_fault_manager::RosbagFileInfo older;
  older.fault_code = "OLDER";
  older.owner = kOwner;
  older.file_path = (temp_dir_ / "fault_OLDER_1000").string();
  older.format = "mcap";
  older.size_bytes = 1;
  older.created_at_ns = 1000;
  seed_rosbag_rows(sweep_failing_storage, {older});
  RosbagCapture capture(node_.get(), &sweep_failing_storage, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/sweep_failure_probe");
  capture.on_fault_confirmed(rec("SWEEP_FAILS"));
  EXPECT_TRUE(wait_for_row(sweep_failing_storage, rec("SWEEP_FAILS"), std::chrono::milliseconds(8000)));
  // The sweep runs in the same store as the insert, which this waits out.
  capture.wait_for_stored_recordings();

  auto row = sweep_failing_storage.get_rosbag_file(rec("SWEEP_FAILS"));
  ASSERT_TRUE(row.has_value()) << "the metadata store succeeded, so its row must be there";
  // Without this the test would pass on a build where eviction never engaged, and
  // would be proving nothing about a failing sweep at all.
  ASSERT_GT(sweep_failing_storage.sweep_attempts, 0u) << "the quota sweep never ran";
  EXPECT_TRUE(std::filesystem::exists(row->file_path))
      << "a failing quota sweep discarded a bag whose row is already committed";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFailingStoreLeavesNoBagOnTheImmediatePath) {
  // duration_after_sec == 0 closes and stores the bag inside on_fault_confirmed()
  // rather than in the post-roll finalise, and only the finalise was ever covered
  // for a failing store. Nothing catches it here: in production the capture pool
  // logs the exception and moves on, leaving a directory no row names - unreachable,
  // because retrieval goes through the rows, and uncounted, because the quota
  // enumerates rows, so it is never evicted either and accumulates per failure.
  RosbagMetadataFailingStorage failing_storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &failing_storage, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/immediate_store_probe");
  // The buffer has to hold something, or the confirmation returns before it ever
  // opens a bag and there is nothing for the store to fail on.
  EXPECT_NO_THROW(capture.on_fault_confirmed(rec("IMMEDIATE_STORE_FAILS")));
  spin_for(std::chrono::milliseconds(200));

  ASSERT_GT(failing_storage.store_attempts, 0u)
      << "fill_buffer() buffered nothing, so the confirmation returned before opening a bag and the "
         "assertions below hold for the wrong reason";
  EXPECT_FALSE(failing_storage.get_rosbag_file(rec("IMMEDIATE_STORE_FAILS")).has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "a bag that no row can reference must not be left on disk";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, TheStorageQuotaEngagesOnABoundaryRecording) {
  // max_total_storage_mb is documented but every boundary test runs at 50, where
  // eviction never engages, so nothing showed a post-fault-only recording is subject
  // to the quota at all. Both ends of the range are driven here, and the generous
  // half is what makes the strict half mean something: without it, "no bag" would be
  // indistinguishable from "no recording was ever made".
  auto snapshot_config = create_snapshot_config();

  {
    auto generous = create_rosbag_config();
    generous.duration_after_sec = 0.4;
    RosbagCapture capture(node_.get(), storage_.get(), generous, snapshot_config);
    capture.start();
    // Nothing has published yet, so the buffer is empty and this takes the boundary
    // path - the startup case, not just the one after a window closes.
    capture.on_fault_confirmed(rec("QUOTA_ROOMY"));
    ASSERT_TRUE(wait_for_row(rec("QUOTA_ROOMY"), std::chrono::milliseconds(8000)));
    auto row = storage_->get_rosbag_file(rec("QUOTA_ROOMY"));
    ASSERT_TRUE(row.has_value());
    EXPECT_TRUE(std::filesystem::exists(row->file_path));
    capture.stop();
  }

  {
    auto strict = create_rosbag_config();
    strict.duration_after_sec = 0.4;
    // The bottom of the range: no bag fits, so the sweep evicts every older
    // recording. The one just stored is over the quota on its own and stays.
    strict.max_total_storage_mb = 0;
    RosbagCapture capture(node_.get(), storage_.get(), strict, snapshot_config);
    capture.start();
    capture.on_fault_confirmed(rec("QUOTA_TIGHT"));
    ASSERT_TRUE(wait_for_row(rec("QUOTA_TIGHT"), std::chrono::milliseconds(8000)))
        << "a recording larger than the quota was deleted by its own sweep";
    // The sweep runs on the store worker right after the row is stored.
    capture.wait_for_stored_recordings();
    EXPECT_TRUE(std::filesystem::exists(storage_->get_rosbag_file(rec("QUOTA_TIGHT"))->file_path));

    EXPECT_FALSE(storage_->get_rosbag_file(rec("QUOTA_ROOMY")).has_value())
        << "the quota did not engage on a post-fault-only recording";
    capture.stop();
  }
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, ARecordingWithoutAPostRollCarriesAManifestToo) {
  // The other finalisation path: no post-fault window, so the bag is closed and
  // stored inside the confirmation itself.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/manifest_immediate_probe");
  capture.on_fault_confirmed(rec("MANIFEST_IMMEDIATE"));

  auto row = storage_->get_rosbag_file(rec("MANIFEST_IMMEDIATE"));
  ASSERT_TRUE(row.has_value());
  const auto manifest = read_manifest(row->file_path);
  ASSERT_TRUE(manifest.is_object()) << "a recording closed without a post-roll carries no manifest.json";
  EXPECT_EQ(manifest["manifest_version"], 1);
  EXPECT_EQ(manifest["recording_id"], row->recording_id);
  EXPECT_EQ(manifest["created_at_ns"], row->created_at_ns);
  ASSERT_EQ(manifest["files"].size(), 1u);
  const auto file = std::filesystem::path(row->file_path) / manifest["files"][0]["name"].get<std::string>();
  EXPECT_EQ(manifest["files"][0]["size"], std::filesystem::file_size(file));
  EXPECT_EQ(manifest["total_bytes"], std::filesystem::file_size(file));
  EXPECT_EQ(manifest["files"][0]["sha256"],
            ros2_medkit_fault_manager::core::sha256_file_hex(file.string()).value_or(""));

  // One recording, and no path claim left next to it.
  EXPECT_EQ(count_bag_dirs(), 1u);
  capture.stop();
}

// @verifies REQ_INTEROP_088
TEST_F(RosbagCaptureIntegrationTest, ARecordingNeverTakesOverAnExistingBagDirectory) {
  // The bag name carries the millisecond the path is generated in, and nothing made
  // that unique. A capture landing on a name an earlier recording owns failed to
  // open - and its cleanup then removed the earlier recording's directory. Every
  // millisecond of the next 600 is taken here, so the confirmation below collides
  // whenever it runs inside that window.
  constexpr int64_t kTakenMs = 600;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/path_collision_probe");

  const int64_t first_taken_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
          .count();
  std::vector<std::filesystem::path> taken;
  for (int64_t offset = 0; offset < kTakenMs; ++offset) {
    taken.push_back(temp_dir_ / RosbagCapture::bag_directory_name("PATH_COLLISION", first_taken_ms + offset));
    std::filesystem::create_directories(taken.back());
    std::ofstream(taken.back() / "earlier_recording") << "kept";
  }

  capture.on_fault_confirmed(rec("PATH_COLLISION"));

  auto row = storage_->get_rosbag_file(rec("PATH_COLLISION"));
  ASSERT_TRUE(row.has_value()) << "a taken bag name cost the fault its recording";
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(row->file_path) / "metadata.yaml"));
  for (const auto & earlier : taken) {
    ASSERT_NE(earlier.string(), row->file_path) << "the recording was written into an earlier one's directory";
    ASSERT_TRUE(std::filesystem::exists(earlier / "earlier_recording")) << earlier << " was removed";
  }
  // One new directory, and no path claim left next to it.
  EXPECT_EQ(count_bag_dirs(), static_cast<size_t>(kTakenMs) + 1u);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ABoundaryRecordingSplitsAndReportsTheWholeBag) {
  // max_bag_size_mb is the other documented knob no boundary test moves off its
  // default. Past it rosbag2 splits the recording into several files, and the stored
  // size has to be the sum over the directory rather than whatever file happened to
  // be open - a row that under-reports its own bag misleads the quota that evicts it.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 2.0;
  rosbag_config.max_bag_size_mb = 1;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();
  capture.on_fault_confirmed(rec("SPLIT_BOUNDARY"));  // empty buffer -> post-fault-only

  auto pub = node_->create_publisher<std_msgs::msg::String>("/split_probe", 10);
  std_msgs::msg::String msg;
  msg.data = std::string(200 * 1024, 'x');
  for (int i = 0; i < 30; ++i) {
    pub->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row(rec("SPLIT_BOUNDARY"), std::chrono::milliseconds(12000)));
  auto row = storage_->get_rosbag_file(rec("SPLIT_BOUNDARY"));
  ASSERT_TRUE(row.has_value());

  size_t data_files = 0;
  for (const auto & entry : std::filesystem::directory_iterator(row->file_path)) {
    const auto name = entry.path().filename();
    if (entry.is_regular_file() && name != "metadata.yaml" && name != "manifest.json") {
      ++data_files;
    }
  }
  ASSERT_GT(data_files, 1u) << "the recording never split, so the sum over the split is untested";

  // The manifest names every file of the split, in metadata.yaml order, with the
  // size and sha256 the file has on disk.
  const auto manifest = read_manifest(row->file_path);
  ASSERT_TRUE(manifest.is_object()) << "a finalised recording carries no manifest.json";
  EXPECT_EQ(manifest["recording_id"], row->recording_id);
  EXPECT_EQ(manifest["format"], "mcap");
  EXPECT_EQ(manifest["created_at_ns"], row->created_at_ns);
  ASSERT_EQ(manifest["files"].size(), data_files);
  const auto metadata = YAML::LoadFile((std::filesystem::path(row->file_path) / "metadata.yaml").string());
  const auto relative_paths = metadata["rosbag2_bagfile_information"]["relative_file_paths"];
  ASSERT_EQ(relative_paths.size(), data_files);
  uint64_t total_bytes = 0;
  for (size_t i = 0; i < data_files; ++i) {
    const auto & entry = manifest["files"][i];
    const std::string name = entry["name"];
    EXPECT_EQ(name, relative_paths[i].as<std::string>());
    const auto file = std::filesystem::path(row->file_path) / name;
    EXPECT_EQ(entry["size"], std::filesystem::file_size(file));
    EXPECT_EQ(entry["sha256"], ros2_medkit_fault_manager::core::sha256_file_hex(file.string()).value_or(""));
    total_bytes += entry["size"].get<uint64_t>();
  }
  EXPECT_EQ(manifest["total_bytes"], total_bytes);

  // The stored size is the whole directory, manifest included.
  size_t directory_bytes = 0;
  for (const auto & entry : std::filesystem::directory_iterator(row->file_path)) {
    directory_bytes += entry.file_size();
  }
  EXPECT_EQ(row->size_bytes, directory_bytes);
  EXPECT_GT(row->size_bytes, 1024u * 1024u) << "the stored size covers one file of the split rather than the bag";
  EXPECT_GT(bag_message_count(row->file_path), 0);

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFaultAttachingToABoundaryRecordingWidensItsScope) {
  // The change dimension: entities are not fixed for the life of a recording. A
  // second fault attaching to a post-fault-only bag needs its own topics in it from
  // the attach onwards, or its row serves a recording holding none of its data. The
  // widening leg had no test on a boundary-opened recording.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_after_sec = 2.0;
  auto snapshot_config = create_snapshot_config();

  auto node_c = std::make_shared<rclcpp::Node>("widen_source_c");
  auto node_d = std::make_shared<rclcpp::Node>("widen_source_d");
  // Publishes throughout and never faults. Without it the test would also pass on a
  // recording that gave up on scoping and wrote everything, which is the failure the
  // widening is supposed to avoid rather than a way of achieving it.
  auto node_bystander = std::make_shared<rclcpp::Node>("widen_source_bystander");
  auto pub_c = node_c->create_publisher<std_msgs::msg::String>("/widen_c", 10);
  auto pub_d = node_d->create_publisher<std_msgs::msg::String>("/widen_d", 10);
  auto pub_bystander = node_bystander->create_publisher<std_msgs::msg::String>("/widen_bystander", 10);

  rclcpp::Clock clock;
  storage_->report_fault_event(FaultId{"WIDEN_C", "/widen_source_c"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "widen c", "/widen_source_c",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event(FaultId{"WIDEN_D", "/widen_source_d"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "widen d", "/widen_source_d",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  // The fault that opens the boundary recording needs a reported source too, or its
  // scope resolves to nothing and the recording degrades to writing every topic -
  // which is what the bystander assertion below catches.
  storage_->report_fault_event(FaultId{"WIDEN_C2", "/widen_source_c"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "widen c2", "/widen_source_c",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();
  // Let the capture subscribe to both topics before anything is confirmed, so the
  // widening is what decides whether D's messages are written, not the subscription.
  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 20; ++i) {
    pub_c->publish(msg);
    pub_d->publish(msg);
    pub_bystander->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed({"WIDEN_C", "/widen_source_c"});
  ASSERT_TRUE(wait_for_row({"WIDEN_C", "/widen_source_c"}, std::chrono::milliseconds(12000)));

  // Buffer drained by C's flush: this one is the boundary, scoped to C alone.
  capture.on_fault_confirmed({"WIDEN_C2", "/widen_source_c"});
  spin_for(std::chrono::milliseconds(300));
  // D confirms inside that window and attaches, so its topics join from here on.
  capture.on_fault_confirmed({"WIDEN_D", "/widen_source_d"});
  for (int i = 0; i < 30; ++i) {
    pub_c->publish(msg);
    pub_d->publish(msg);
    pub_bystander->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row({"WIDEN_D", "/widen_source_d"}, std::chrono::milliseconds(12000)));
  auto row_d = storage_->get_rosbag_file({"WIDEN_D", "/widen_source_d"});
  ASSERT_TRUE(row_d.has_value());
  EXPECT_TRUE(bag_has_topic(row_d->file_path, "/widen_d"))
      << "the attached fault's row serves a boundary recording holding none of its topics";
  EXPECT_TRUE(bag_has_topic(row_d->file_path, "/widen_c")) << "the recording lost the topics it was opened for";
  EXPECT_FALSE(bag_has_topic(row_d->file_path, "/widen_bystander"))
      << "the recording is writing every topic, so it is not scoped and the widening proves nothing";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FaultClearedBeforeConfirmed) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();

  // Prefail then clear (fault didn't confirm)
  capture.on_fault_prefailed(rec("CLEARED_EARLY"));
  spin_for(std::chrono::milliseconds(50));
  capture.on_fault_cleared(rec("CLEARED_EARLY"));

  // Should not crash
  spin_for(std::chrono::milliseconds(100));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ConfirmedWithoutPrefailed) {
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

  capture.start();

  // Direct confirm (edge case)
  capture.on_fault_confirmed(rec("DIRECT_CONFIRM"));
  spin_for(std::chrono::milliseconds(200));

  capture.stop();
}

// The fault services accept a code of up to `kMaxFaultCodeLength` (256), and
// this names a directory after one. Those two limits answer to different
// things - one to the published API contract, one to `NAME_MAX` - so the name
// has to hold at the longest code the services will admit rather than assume
// the validator keeps it short. It did not before: at 256 the component ran to
// 276 bytes and the bag was silently never written, because the failure is
// caught and logged inside `flush_to_bag`.
TEST(RosbagBagDirectoryNameTest, StaysWithinNameMaxAtTheLongestAcceptedFaultCode) {
  // Budgeted against a file rosbag2 actually creates. The storage plugins name
  // the data file "<component>_<n>.<ext>" with a `.db3` or `.mcap` extension -
  // "sqlite3" is a storage id and never appears in a filename - so the longest
  // that reaches in practice is "_999.mcap".
  constexpr size_t kNameMax = 255;
  const std::string longest_writer_suffix = "_999.mcap";
  constexpr int64_t kTimestampMs = 1785441426087;

  for (size_t length : {size_t{1}, size_t{128}, size_t{223}, size_t{224}, size_t{256}}) {
    const std::string code(length, 'F');
    const std::string name = RosbagCapture::bag_directory_name(code, kTimestampMs);
    EXPECT_LE(name.size() + longest_writer_suffix.size(), kNameMax)
        << "component " << name.size() << " bytes at fault_code length " << length;
    EXPECT_EQ(name.rfind("fault_", 0), 0u);
    EXPECT_NE(name.find(std::to_string(kTimestampMs)), std::string::npos);
  }
}

// Below the budget the code is carried whole - the bound must not shorten
// every name, only the ones that would not fit.
TEST(RosbagBagDirectoryNameTest, KeepsAShortFaultCodeVerbatim) {
  EXPECT_EQ(RosbagCapture::bag_directory_name("MOTOR_OVERHEAT", 1785441426087), "fault_MOTOR_OVERHEAT_1785441426087");
}

// The collision truncation introduces, pinned at the timestamp that makes it
// reachable. Two distinct codes agreeing on every kept byte must still name
// different directories: `rosbag_files.file_path` has no UNIQUE constraint and
// two rows sharing one bag is a supported state, so a collision would be
// written rather than refused, and the losing writer's failure is swallowed by
// `flush_to_bag`. Same millisecond on purpose - the timestamp cannot be what
// separates them here.
TEST(RosbagBagDirectoryNameTest, TruncatedCodesSharingEveryKeptByteStillDiffer) {
  constexpr int64_t kSameTimestampMs = 1785441426087;
  const std::string a(256, 'F');
  const std::string b = std::string(255, 'F') + "G";
  ASSERT_EQ(a.substr(0, 200), b.substr(0, 200)) << "the two codes must share the kept prefix for this to bite";

  EXPECT_NE(RosbagCapture::bag_directory_name(a, kSameTimestampMs),
            RosbagCapture::bag_directory_name(b, kSameTimestampMs));
}

// The same code must always name the same directory, or a lookup built from a
// remembered path would miss.
TEST(RosbagBagDirectoryNameTest, IsDeterministicForOneCode) {
  const std::string code(256, 'F');
  EXPECT_EQ(RosbagCapture::bag_directory_name(code, 1785441426087),
            RosbagCapture::bag_directory_name(code, 1785441426087));
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST_F(RosbagCaptureIntegrationTest, AFaultClearedWhileItsBagWasOpeningGetsNoRow) {
  // on_fault_cleared() drops the code from the recording state only when the guard is
  // already published. A clear that arrives while the recording is still being opened
  // misses that window, and the row it leaves behind has nothing left to remove it -
  // auto-cleanup has already run. The clear is applied straight to the store here,
  // which is that race without having to hit it.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.4;
  rosbag_config.auto_cleanup = true;
  auto snapshot_config = create_snapshot_config();

  rclcpp::Clock clock;
  storage_->report_fault_event(FaultId{"CLEARED_WHILE_OPENING", "/test_source"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "cleared while opening", "/test_source",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();
  capture.on_fault_confirmed({"CLEARED_WHILE_OPENING", "/test_source"});
  storage_->clear_fault({"CLEARED_WHILE_OPENING", "/test_source"});
  spin_for(std::chrono::milliseconds(1500));
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage_->get_rosbag_file({"CLEARED_WHILE_OPENING", "/test_source"}).has_value())
      << "a fault cleared before its recording finalised kept a row nothing will ever remove";
  EXPECT_EQ(count_bag_dirs(), 0u) << "the bag nobody references any more was left on disk";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFaultPastTheAttachmentCapStillGetsItsTopicsRecorded) {
  // The cap withholds the lookup key, not the data - that is what the comment on it and
  // the configuration docs both say. In entity mode it withheld the data too: returning
  // before the scope was widened left the recording ignorant of the over-cap fault's
  // topics, and should_capture_topic() then dropped every message it published.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 3.0;
  auto snapshot_config = create_snapshot_config();

  auto node_primary = std::make_shared<rclcpp::Node>("cap_primary_source");
  auto node_late = std::make_shared<rclcpp::Node>("cap_late_source");
  auto pub_primary = node_primary->create_publisher<std_msgs::msg::String>("/cap_primary", 10);
  auto pub_late = node_late->create_publisher<std_msgs::msg::String>("/cap_late", 10);

  rclcpp::Clock clock;
  const ros2_medkit_fault_manager::DebounceConfig debounce{};
  storage_->report_fault_event(FaultId{"CAP_PRIMARY", "/cap_primary_source"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "cap primary", "/cap_primary_source",
                               clock.now().nanoseconds(), debounce);
  storage_->report_fault_event(FaultId{"CAP_LATE", "/cap_late_source"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "cap late", "/cap_late_source",
                               clock.now().nanoseconds(), debounce);

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 20; ++i) {
    pub_primary->publish(msg);
    pub_late->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed({"CAP_PRIMARY", "/cap_primary_source"});
  // Fill the attachment set past its cap, then confirm the one whose topics matter.
  // The fillers report the PRIMARY node as their source on purpose: a fault whose
  // scope cannot be resolved widens the recording to every topic, which would let the
  // late fault's topic into the bag for a reason that has nothing to do with the cap.
  for (int i = 0; i < 40; ++i) {
    const std::string filler = "CAP_FILLER_" + std::string(i < 10 ? "0" : "") + std::to_string(i);
    storage_->report_fault_event(FaultId{filler, "/cap_primary_source"}, fd::ReportKind::kFailed,
                                 ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "cap filler", "/cap_primary_source",
                                 clock.now().nanoseconds(), debounce);
    capture.on_fault_confirmed({filler, "/cap_primary_source"});
  }
  capture.on_fault_confirmed({"CAP_LATE", "/cap_late_source"});
  for (int i = 0; i < 30; ++i) {
    pub_primary->publish(msg);
    pub_late->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row({"CAP_PRIMARY", "/cap_primary_source"}, std::chrono::milliseconds(12000)));
  auto row = storage_->get_rosbag_file({"CAP_PRIMARY", "/cap_primary_source"});
  ASSERT_TRUE(row.has_value());
  EXPECT_FALSE(storage_->get_rosbag_file({"CAP_LATE", "/cap_late_source"}).has_value())
      << "the cap is supposed to withhold the lookup key";
  EXPECT_TRUE(bag_has_topic(row->file_path, "/cap_primary")) << "the recording lost the topics it was opened for";
  EXPECT_TRUE(bag_has_topic(row->file_path, "/cap_late"))
      << "an over-cap fault's topics never reached the bag, so the burst's black box is missing its data";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AnUnusualExceptionFromTheStoreDoesNotEscape) {
  // The helper documents "never throws" because it is reached from ~RosbagCapture via
  // stop(), and a destructor is implicitly noexcept. Catching std::exception only made
  // that a claim rather than a fact: the storage interface says nothing about what a
  // backend throws.
  RosbagNonStandardThrowStorage odd_storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &odd_storage, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/odd_throw_probe");
  EXPECT_NO_THROW(capture.on_fault_confirmed(rec("ODD_THROW")));
  ASSERT_GT(odd_storage.store_attempts, 0u) << "the store was never reached, so nothing was caught";

  EXPECT_FALSE(odd_storage.get_rosbag_file(rec("ODD_THROW")).has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "the bag survived a failed store";

  EXPECT_NO_THROW(capture.stop());
}

TEST_F(RosbagCaptureIntegrationTest, ReconfirmingTheRecordingsOwnFaultResolvesNoScope) {
  // A level-triggered reporter re-confirms the same fault for as long as it is failing.
  // Each of those repeats reaches a fault already owning the running recording and can
  // do nothing with an entity scope, so resolving one - a fault-store read plus a graph
  // enumeration per topic - is pure cost on a hot path.
  auto counting_storage = std::make_unique<RosbagFaultLookupCountingStorage>();
  auto * storage_ptr = counting_storage.get();

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_after_sec = 2.0;
  auto snapshot_config = create_snapshot_config();

  auto source = std::make_shared<rclcpp::Node>("reconfirm_source");
  auto pub = source->create_publisher<std_msgs::msg::String>("/reconfirm_probe", 10);

  rclcpp::Clock clock;
  storage_ptr->report_fault_event(FaultId{"RECONFIRMED", "/reconfirm_source"}, fd::ReportKind::kFailed,
                                  ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "reconfirmed", "/reconfirm_source",
                                  clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_ptr, rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 20; ++i) {
    pub->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed({"RECONFIRMED", "/reconfirm_source"});
  const size_t after_first = storage_ptr->lookups;

  constexpr int kRepeats = 20;
  for (int i = 0; i < kRepeats; ++i) {
    capture.on_fault_confirmed({"RECONFIRMED", "/reconfirm_source"});
  }

  EXPECT_LT(storage_ptr->lookups - after_first, static_cast<size_t>(kRepeats))
      << "every repeat resolved an entity scope it cannot use";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ConcurrentCapturesInOneProcessSurviveEachOthersPluginTraffic) {
  // The storage-plugin loader's state is PROCESS-GLOBAL: class_loader keys one
  // registry of loaded libraries by library path, so every writer of a format shares
  // one shared-library handle no matter which capture opened it. A lock that is an
  // instance member cannot order two captures against each other, and the failure is
  // a double dlclose - the winner zeroes the handle, the loser calls a null
  // deallocate and the process dies inside rcutils_unload_shared_library.
  //
  // Three threads therefore run at once, in the production shape. Two construct and
  // destroy captures, whose constructors probe a backend by opening and closing a
  // throwaway bag. One stands in for the capture pool and confirms faults, which
  // OPENS bags. This thread spins, so it is the executor: the post-fault timer fires
  // here and CLOSES them. Every pairing of an open against a close is crossed, across
  // instance boundaries, which is the part no single-instance test reaches.
  //
  // Two claims are falsifiable here, and both were checked by mutation.
  //
  // Make the plugin lock per-thread rather than process-wide: this segfaults, 3 runs
  // of 3.
  //
  // Close the finalise's writer under writer_mutex_ instead, so that lock is held
  // across the plugin lock while open_bag_writer() takes them the other way round:
  // this deadlocks, not crashes, on the first run. The confirming thread holds the
  // plugin lock waiting for writer_mutex_ while the finalise holds writer_mutex_
  // waiting for the plugin lock. A bare SIGTERM does not end it, because rclcpp's
  // handler runs into the same deadlock - but ctest is not fooled by that: it reaps
  // the hung process at this test's own TIMEOUT and reports the failure by name,
  // which is what CI actually shows for this variant, not an indefinitely hung run.
  //
  // Both halves need the confirmations to come off THIS thread; one thread cannot
  // deadlock against itself. The cycle also needs the close to sit where the design
  // puts it, OUTSIDE post_fault_timer_mutex_: a close moved back inside that lock
  // cannot deadlock, because a confirmation blocks on post_fault_timer_mutex_ in
  // attach_to_active_recording() before it ever reaches the plugin lock - it just
  // stalls every confirmation for the length of a bag close, which is the cost the
  // design declines to pay. That variant passes, 3 runs of 3, so it is not what this
  // test pins.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  // Short windows on purpose: the post-fault timer then fires often, so this thread
  // is closing bags for most of the run rather than a handful of times.
  rosbag_config.duration_after_sec = 0.1;
  auto snapshot_config = create_snapshot_config();

  // lazy_start, so the probing captures never create subscriptions on the shared
  // node. Concurrent create_generic_subscription() on ONE node is a different race
  // (the rcutils_hash_map one, serialised per instance by node_ops_mutex_), and
  // letting it fire here would make a crash unattributable.
  auto probe_config = create_rosbag_config();
  probe_config.lazy_start = true;

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  auto pub = node_->create_publisher<std_msgs::msg::String>("/plugin_race_probe", 10);
  capture.start();
  publish_for(pub, std::chrono::milliseconds(600));

  std::atomic<bool> stop_racers{false};
  std::atomic<int> probes_done{0};
  auto probe_loop = [&]() {
    while (!stop_racers.load()) {
      RosbagCapture probe(node_.get(), storage_.get(), probe_config, snapshot_config);
      probes_done.fetch_add(1);
    }
  };
  std::thread racer_a(probe_loop);
  std::thread racer_b(probe_loop);

  // The capture pool's stand-in. Each confirmation either opens a bag or attaches to
  // the window this thread's timer is about to close; only this thread ever confirms,
  // which is the contract the production caller keeps via the node rosbag mutex.
  std::atomic<int> confirms_done{0};
  std::thread confirmer([&]() {
    int n = 0;
    while (!stop_racers.load()) {
      capture.on_fault_confirmed(rec("PLUGIN_RACE_" + std::to_string(n++)));
      confirms_done.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  // This thread is the executor for the whole run: spinning is what fires the
  // post-fault timer, so every recording the confirmer opens is closed here.
  // Scaled by test_time_scale(): an instrumented open/close/dlclose cycle does
  // less work per wall-clock second, so the window has to grow to still cross
  // the same amount of traffic under a sanitizer job.
  publish_for(pub, scaled(std::chrono::milliseconds(5000)));

  stop_racers.store(true);
  racer_a.join();
  racer_b.join();
  confirmer.join();

  // A crash or a hang is the real assertion; these say the run did the work it
  // claims. Traffic that never got going would leave the opens and closes uncrossed
  // and prove nothing, and rows are what say the recordings really finalised while
  // the loader was under load. Thresholds scaled the same way as the window above,
  // so a longer scaled window still demands proportionally as much work rather than
  // just a longer wait for the same absolute count.
  EXPECT_GT(probes_done.load(), scaled(50)) << "the probing threads barely ran, so no open/close traffic was crossed";
  EXPECT_GT(confirms_done.load(), scaled(50))
      << "the confirming thread barely ran, so few bags were opened off-executor";
  size_t rows = 0;
  for (int i = 0; i < confirms_done.load(); ++i) {
    if (storage_->get_rosbag_file(rec("PLUGIN_RACE_" + std::to_string(i))).has_value()) {
      ++rows;
    }
  }
  EXPECT_GT(rows, static_cast<size_t>(scaled(10)))
      << "recordings did not finalise while the plugin loader was under load";

  capture.stop();
}

// A topic whose message package is not installed where the fault manager runs
// (nav2_msgs in a medkit image without Nav2) fails to subscribe the same way on
// every try. In the broad modes the discovery timer retries unsubscribed topics
// every 500 ms for the whole run, and each try logged a WARN: about 11 MB/min of
// fault_manager log with four Nav2 robots. One WARN per topic and type, then no
// retry until the type changes or start() runs again (a fault manager restart).
TEST_F(RosbagCaptureTest, UnloadableTypeWarnsOnceAndIsNotRetried) {
  auto rosbag_config = create_rosbag_config();
  RosbagCapture::StorageProbeFn all_usable = [](const std::string &) -> std::optional<std::string> {
    return std::nullopt;
  };
  RosbagCapture rb(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), all_usable);

  const std::string topic = "/robot1/follow_path/_action/feedback";
  const std::string missing = "medkit_test_missing_pkg/msg/Feedback";
  const std::string warn = "Failed to create subscription for '" + topic + "'";

  LogCapture capture;
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(rb.subscribe_with_type(topic, missing)) << "try " << i;
  }
  EXPECT_EQ(capture.count(warn), 1);
  EXPECT_EQ(capture.count("medkit_test_missing_pkg"), 1) << "the WARN names the package once";

  // Another topic with the same missing type is its own case.
  EXPECT_FALSE(rb.subscribe_with_type("/robot2/follow_path/_action/feedback", missing));
  EXPECT_FALSE(rb.subscribe_with_type("/robot2/follow_path/_action/feedback", missing));
  EXPECT_EQ(capture.count("Failed to create subscription for '/robot2/follow_path/_action/feedback'"), 1);

  // The topic's type changes: tried again, and the result is logged again.
  EXPECT_FALSE(rb.subscribe_with_type(topic, "medkit_test_missing_pkg/msg/Other"));
  EXPECT_EQ(capture.count(warn), 2);

  // A type this process can load subscribes the topic.
  EXPECT_TRUE(rb.subscribe_with_type(topic, "std_msgs/msg/String"));
  EXPECT_EQ(capture.count(warn), 2);
}

TEST_F(RosbagCaptureTest, UnloadableTypeIsTriedAgainAfterARestart) {
  auto rosbag_config = create_rosbag_config();
  RosbagCapture::StorageProbeFn all_usable = [](const std::string &) -> std::optional<std::string> {
    return std::nullopt;
  };
  RosbagCapture rb(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), all_usable);

  const std::string topic = "/robot1/bond";
  const std::string missing = "medkit_test_missing_pkg/msg/Status";
  const std::string warn = "Failed to create subscription for '" + topic + "'";

  LogCapture capture;
  EXPECT_FALSE(rb.subscribe_with_type(topic, missing));
  EXPECT_FALSE(rb.subscribe_with_type(topic, missing));
  EXPECT_EQ(capture.count(warn), 1);

  rb.stop();
  rb.start();
  EXPECT_FALSE(rb.subscribe_with_type(topic, missing));
  EXPECT_EQ(capture.count(warn), 2);
}

/// Storage whose rosbag link removals are applied and then reported in doubt, as a commit whose
/// reply never arrived. Reads keep working.
class InDoubtRemovalStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    auto applied = InMemoryFaultStorage::apply_rosbag_changes(changes);
    if (!changes.remove.empty()) {
      ++removals_in_doubt;
      throw ros2_medkit_fault_manager::RosbagCommitInDoubt("the reply to COMMIT never arrived");
    }
    return applied;
  }

  int removals_in_doubt = 0;
};

// A step in doubt ends the pass with its own WARN. A read after it finds the applied removal, and
// must not add a WARN that nothing is left.
TEST(RosbagCapture, FloorPassWarnsOnceWhenTheStepFails) {
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("floor_pass_in_doubt_node");
  InDoubtRemovalStorage storage;
  const auto dir = std::filesystem::temp_directory_path() / ("floor_in_doubt_" + std::to_string(::getpid()));
  const auto bag = dir / "fault_IN_DOUBT_1";
  std::filesystem::create_directories(bag);
  std::ofstream(bag / "data.mcap") << "payload";
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "IN_DOUBT";
  row.file_path = bag.string();
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(row.file_path);
  row.format = "mcap";
  row.size_bytes = 7;
  row.created_at_ns = 1;
  seed_rosbag_rows(storage, {row});

  RosbagConfig config;
  config.enabled = false;  // no ring buffer: only the floor pass runs
  config.storage_path = dir.string();
  auto worker =
      std::make_shared<RetentionWorker>(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline);
  auto retention =
      std::make_shared<RosbagRetention>(storage, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  ros2_medkit_fault_manager::core::FlatParams params;
  params["min_free_disk_mb"] = int64_t{1} << 40;  // far above any disk: the floor is never met
  auto parsed = ros2_medkit_fault_manager::core::RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  retention->set_policy(ros2_medkit_fault_manager::core::RetentionMode::kConfigured,
                        std::make_shared<const ros2_medkit_fault_manager::core::RetentionPolicy>(*parsed.policy));
  {
    RosbagCapture capture(node.get(), &storage, config, SnapshotConfig{}, retention, worker);
    LogCapture logs;
    worker->post("floor", [&capture]() {
      capture.run_floor_pass("", 0);
    });
    EXPECT_EQ(storage.removals_in_doubt, 1);
    EXPECT_EQ(logs.count_at(RCUTILS_LOG_SEVERITY_WARN), 1) << "the pass logs one WARN in all";
    EXPECT_EQ(logs.count("the outcome of removing recording"), 1);
    EXPECT_EQ(logs.count("free-space pass stopped below"), 0);
    EXPECT_TRUE(storage.get_all_rosbag_files().empty()) << "the removal was not applied";
    EXPECT_TRUE(std::filesystem::exists(bag)) << "a removal in doubt removed the directory";
  }
  node.reset();
  rclcpp::shutdown();
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
}

// ---------------------------------------------------------------------------
// /medkit/fault_events: the raw FAILED/PASSED reports inside the recording
// ---------------------------------------------------------------------------

namespace {

struct ReadEvent {
  std::string type;
  nlohmann::json body;
};

std::vector<ReadEvent> read_fault_events(const std::string & bag_path) {
  rosbag2_cpp::Reader reader;
  reader.open(bag_path);
  std::string type;
  for (const auto & topic : reader.get_all_topics_and_types()) {
    if (topic.name == RosbagCapture::kFaultEventsTopic) {
      type = topic.type;
    }
  }
  rclcpp::Serialization<std_msgs::msg::String> serializer;
  std::vector<ReadEvent> events;
  while (reader.has_next()) {
    auto msg = reader.read_next();
    if (msg->topic_name != RosbagCapture::kFaultEventsTopic) {
      continue;
    }
    rclcpp::SerializedMessage serialized(*msg->serialized_data);
    std_msgs::msg::String text;
    serializer.deserialize_message(&serialized, &text);
    events.push_back({type, nlohmann::json::parse(text.data)});
  }
  return events;
}

}  // namespace

TEST_F(RosbagCaptureIntegrationTest, ReportsBeforeTheConfirmAreInTheBagInTimeOrderEvenBeforeALazyStart) {
  // A loose connector: FAILED, PASSED, FAILED before the fault confirms. The fault
  // manager keeps only state transitions, so the recording is the one place this
  // pattern can survive. The capture is lazy and not started yet - the reports
  // must not wait for it. No topic publishes, so this is the post-fault-only
  // recording, which writes the held reports itself.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.lazy_start = true;
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());

  capture.record_fault_report("LOOSE", true, 2, "contact lost", "/io_board");
  capture.record_fault_report("LOOSE", false, 2, "contact back", "/io_board");
  capture.record_fault_report("OTHER", true, 1, "other", "/other");
  capture.record_fault_report("LOOSE", true, 2, "contact lost", "/io_board");

  capture.on_fault_prefailed(FaultId{"LOOSE", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"LOOSE", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"LOOSE", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto events = read_fault_events(
      storage_->get_rosbag_file(FaultId{"LOOSE", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(events.size(), 4u);
  EXPECT_EQ(events[0].type, "std_msgs/msg/String");
  const std::vector<std::pair<std::string, std::string>> expected = {
      {"LOOSE", "FAILED"}, {"LOOSE", "PASSED"}, {"OTHER", "FAILED"}, {"LOOSE", "FAILED"}};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(events[i].body["fault_code"], expected[i].first) << i;
    EXPECT_EQ(events[i].body["event"], expected[i].second) << i;
  }
  EXPECT_EQ(events[0].body["severity"], 2);
  EXPECT_EQ(events[0].body["description"], "contact lost");
  EXPECT_EQ(events[0].body["source_id"], "/io_board");
  EXPECT_LE(events[0].body["stamp_ns"].get<int64_t>(), events[3].body["stamp_ns"].get<int64_t>());
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFlappingCodeKeepsItsLastReportsWithoutPushingOtherCodesOut) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.record_fault_report("QUIET", true, 1, "once", "/quiet");
  const int flaps = static_cast<int>(RosbagCapture::kMaxReportsPerCode) + 36;
  for (int i = 0; i < flaps; ++i) {
    capture.record_fault_report("FLAP", i % 2 == 0, 1, std::to_string(i), "/flap");
  }
  capture.on_fault_confirmed(FaultId{"FLAP", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"FLAP", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto events =
      read_fault_events(storage_->get_rosbag_file(FaultId{"FLAP", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  size_t flap_count = 0;
  size_t quiet_count = 0;
  std::string first_flap;
  for (const auto & e : events) {
    if (e.body["fault_code"] == "FLAP") {
      if (flap_count++ == 0) {
        first_flap = e.body["description"];
      }
    } else if (e.body["fault_code"] == "QUIET") {
      ++quiet_count;
    }
  }
  EXPECT_EQ(flap_count, RosbagCapture::kMaxReportsPerCode);
  EXPECT_EQ(first_flap, std::to_string(flaps - static_cast<int>(RosbagCapture::kMaxReportsPerCode)));
  EXPECT_EQ(quiet_count, 1u);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AReportInsideThePostFaultWindowGoesToTheOpenBag) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.5;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.record_fault_report("WINDOW", true, 1, "before", "/src");
  capture.on_fault_confirmed(FaultId{"WINDOW", ros2_medkit_fault_manager::kSharedOwner});
  capture.record_fault_report("WINDOW", false, 1, "after", "/src");
  ASSERT_TRUE(wait_for_row(FaultId{"WINDOW", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto events = read_fault_events(
      storage_->get_rosbag_file(FaultId{"WINDOW", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].body["description"], "before");
  EXPECT_EQ(events[1].body["description"], "after");
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AReportReceivedWhileTheBagIsOpenedIsInIt) {
  // Opening the bag here takes longer than the window. Neither the report before it nor
  // the ones during it may age out, and a report after the held ones were taken must not
  // wait in its ring for the next recording.
  auto rosbag_config = create_rosbag_config();
  const auto window = scaled(std::chrono::milliseconds(300));
  rosbag_config.duration_sec = static_cast<double>(window.count()) / 1000.0;
  rosbag_config.duration_after_sec = rosbag_config.duration_sec;
  rosbag_config.topics = "explicit";
  rosbag_config.include_topics = {"/never_published"};
  HookedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  capture.start();

  capture.record_fault_report("SLOW_OPEN", true, 1, "before", "/src");
  bool bag_was_open = false;
  // Nothing is buffered, so the next read stamps the config record, before the open. The one
  // after it names the bag, and the third, with the bag open, stamps the retained samples.
  const std::filesystem::path bags = rosbag_config.storage_path;
  clock.at_next_read(
      [&]() {
        spin_for(window * 3 / 2);
        capture.record_fault_report("SLOW_OPEN", true, 1, "while opening", "/src");
        clock.at_next_read(
            [&]() {
              bag_was_open = std::filesystem::exists(bags) && !std::filesystem::is_empty(bags);
              capture.record_fault_report("SLOW_OPEN", false, 1, "while open", "/src");
            },
            1);
      },
      kReadsBeforeFlush);
  const FaultId id = rec("SLOW_OPEN");
  capture.on_fault_confirmed(id);
  EXPECT_TRUE(bag_was_open);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));

  std::vector<std::string> descriptions;
  for (const auto & e : read_fault_events(storage_->get_rosbag_file(id)->file_path)) {
    descriptions.push_back(e.body["description"]);
  }
  EXPECT_EQ(descriptions, (std::vector<std::string>{"before", "while opening", "while open"}));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ReportsOlderThanThePreFaultWindowAreLeftOut) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 0.3;
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.record_fault_report("AGED", true, 1, "old", "/src");
  spin_for(std::chrono::milliseconds(500));
  capture.record_fault_report("FRESH", true, 1, "new", "/src");
  capture.on_fault_confirmed(FaultId{"FRESH", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"FRESH", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto events = read_fault_events(
      storage_->get_rosbag_file(FaultId{"FRESH", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].body["description"], "new");
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, HeldReportsAgeOutWithoutANewerReport) {
  // No report after the old one: only the confirmation itself can apply the age limit. The wall
  // clock goes back meanwhile, which must not keep the report either.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 0.3;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  capture.start();
  capture.record_fault_report("AGED", true, 1, "old", "/src");
  clock.step(-std::chrono::seconds(10));
  spin_for(std::chrono::milliseconds(500));
  const FaultId id = rec("LATER");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));
  EXPECT_TRUE(read_fault_events(storage_->get_rosbag_file(id)->file_path).empty());
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AForwardWallClockStepKeepsTheHeldReports) {
  // NTP sets the clock between the reports and the confirmation. The topics stay, so the reports must too.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 60.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  capture.start();
  const FaultId id = rec("NTP_STEP");
  capture.record_fault_report(id.fault_code, true, 1, "before the step", "/src");
  clock.step(std::chrono::hours(1));
  capture.record_fault_report(id.fault_code, true, 1, "after the step", "/src");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));
  std::vector<std::string> descriptions;
  for (const auto & e : read_fault_events(storage_->get_rosbag_file(id)->file_path)) {
    descriptions.push_back(e.body["description"]);
  }
  EXPECT_EQ(descriptions, (std::vector<std::string>{"before the step", "after the step"}));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, TopicsNamedLikeTheRecordsAreNotCapturedInAnyMode) {
  // `ros2 bag play` of an older recording publishes the four record topics.
  auto player = std::make_shared<rclcpp::Node>("bag_player");
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> played;
  for (const char * topic : RosbagCapture::kRecordTopics) {
    played.push_back(player->create_publisher<std_msgs::msg::String>(topic, 10));
  }
  auto battery = player->create_publisher<std_msgs::msg::String>("/medkit/battery", 10);
  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        const auto listed = node_->get_topic_names_and_types();
        return listed.count("/medkit/battery") > 0 &&
               std::all_of(RosbagCapture::kRecordTopics.begin(), RosbagCapture::kRecordTopics.end(),
                           [&listed](const char * topic) {
                             return listed.count(topic) > 0;
                           });
      },
      scaled(std::chrono::milliseconds(10000)), std::chrono::milliseconds(20)));

  for (const char * mode : {"all", "explicit"}) {
    auto rosbag_config = create_rosbag_config();
    rosbag_config.topics = mode;
    rosbag_config.include_topics = {"/medkit/battery", RosbagCapture::kFaultEventsTopic};
    RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
    capture.start();
    // All topics of one pass are subscribed together, so once this one is, the others would be.
    ASSERT_TRUE(wait_for_subscription(battery, scaled(std::chrono::milliseconds(10000)))) << mode;
    for (const char * topic : RosbagCapture::kRecordTopics) {
      EXPECT_EQ(node_->count_subscribers(topic), 0u) << mode << " " << topic;
    }
    capture.stop();
  }
}

TEST_F(RosbagCaptureIntegrationTest, AReportPassesTheEntityFilterAndIsNotHistory) {
  auto source = std::make_shared<rclcpp::Node>("report_scope_source");
  auto pub = source->create_publisher<std_msgs::msg::String>("/report_scope", 10);
  const FaultId id{"SCOPED_REPORT", "/report_scope_source"};
  rclcpp::Clock ros_clock;
  storage_->report_fault_event(id, fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "scoped",
                               id.owner, ros_clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  auto rosbag_config = create_rosbag_config();
  rosbag_config.topics = "entity";
  rosbag_config.duration_sec = 60.0;
  rosbag_config.duration_after_sec = 0.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  // Under /medkit/, but another node's topic and not one of the records: out of scope.
  auto other = std::make_shared<rclcpp::Node>("battery_monitor");
  auto battery = other->create_publisher<std_msgs::msg::String>("/medkit/battery", 10);
  ASSERT_TRUE(wait_for_subscription(battery, scaled(std::chrono::milliseconds(10000))));
  capture.record_fault_report(id.fault_code, true, 1, "scoped", id.owner);
  spin_for(std::chrono::milliseconds(500));
  const auto history_from = std::chrono::steady_clock::now();
  ASSERT_TRUE(deliver(pub, clock, "history", std::chrono::milliseconds(5000)));
  ASSERT_TRUE(deliver(battery, clock, "battery", std::chrono::milliseconds(5000)));
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));
  const double history_max_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - history_from).count();
  const auto row = storage_->get_rosbag_file(id);
  capture.stop();

  EXPECT_EQ(bag_strings(*row), std::vector<std::string>{"history"});
  EXPECT_EQ(read_fault_events(row->file_path).size(), 1u);
  // Counted as history, the report would move the start back by the 500 ms before the first message.
  EXPECT_GT(row->duration_sec, 0.0);
  EXPECT_LT(row->duration_sec, history_max_sec) << "the report was counted as history";
}

TEST_F(RosbagCaptureIntegrationTest, ReportsAreMergedWithTheBufferedTopicsInTimeOrder) {
  // The usual case: sensor history in the ring buffer. The report must sit between
  // the messages published before and after it, on one timeline.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  auto pub = node_->create_publisher<std_msgs::msg::String>("/merge_probe", 10);
  // Wait until the capture subscribed to the probe (discovery retries every 500 ms).
  publish_for(pub, std::chrono::milliseconds(1200));
  capture.record_fault_report("MERGED", true, 1, "between", "/src");
  publish_for(pub, std::chrono::milliseconds(300));
  capture.on_fault_confirmed(FaultId{"MERGED", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"MERGED", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  rosbag2_cpp::Reader reader;
  reader.open(storage_->get_rosbag_file(FaultId{"MERGED", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  std::vector<std::string> order;
  int64_t last_ns = 0;
  while (reader.has_next()) {
    auto msg = reader.read_next();
    // rosbag2 API changed in Iron: Humble uses time_stamp, Iron+ uses recv_timestamp
#ifdef ROSBAG2_USE_OLD_TIMESTAMP_FIELD
    const int64_t stamp = msg->time_stamp;
#else
    const int64_t stamp = msg->recv_timestamp;
#endif
    EXPECT_GE(stamp, last_ns) << msg->topic_name;
    last_ns = stamp;
    if (msg->topic_name == "/merge_probe" || msg->topic_name == RosbagCapture::kFaultEventsTopic) {
      order.push_back(msg->topic_name);
    }
  }
  auto report = std::find(order.begin(), order.end(), RosbagCapture::kFaultEventsTopic);
  ASSERT_NE(report, order.end());
  EXPECT_NE(report, order.begin()) << "no probe message before the report";
  EXPECT_NE(std::next(report), order.end()) << "no probe message after the report";
  capture.stop();
}

// ---------------------------------------------------------------------------
// /medkit/freeze_frame: the confirmation record inside the recording
// ---------------------------------------------------------------------------

namespace {

std::vector<nlohmann::json> read_json_channel(const std::string & bag_path, const std::string & topic) {
  rosbag2_cpp::Reader reader;
  reader.open(bag_path);
  rclcpp::Serialization<std_msgs::msg::String> serializer;
  std::vector<nlohmann::json> frames;
  while (reader.has_next()) {
    auto msg = reader.read_next();
    if (msg->topic_name != topic) {
      continue;
    }
    rclcpp::SerializedMessage serialized(*msg->serialized_data);
    std_msgs::msg::String text;
    serializer.deserialize_message(&serialized, &text);
    frames.push_back(nlohmann::json::parse(text.data));
  }
  return frames;
}

std::vector<nlohmann::json> read_freeze_frames(const std::string & bag_path) {
  return read_json_channel(bag_path, RosbagCapture::kFreezeFrameTopic);
}

/// The capture time of the frame in each /medkit/freeze_frame record, null when it holds none.
std::vector<nlohmann::json> frame_times(const std::string & bag_path) {
  std::vector<nlohmann::json> times;
  for (const auto & record : read_freeze_frames(bag_path)) {
    times.push_back(record["freeze_frame_captured_at_ns"]);
  }
  return times;
}

}  // namespace

TEST_F(RosbagCaptureIntegrationTest, TheConfirmWritesTheFaultAndItsFreezeFrameIntoTheBag) {
  // The store has the freeze frame when the fault confirms (background capture is that
  // fast): the bag must carry it and the fault's state, so a copy taken off the robot
  // needs no store to explain itself.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  rclcpp::Clock clock;
  const int64_t reported_ns = clock.now().nanoseconds();
  storage_->report_fault_event(FaultId{"FROZEN", ros2_medkit_fault_manager::kSharedOwner}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "motor overtemp", "/motor_driver",
                               reported_ns, ros2_medkit_fault_manager::DebounceConfig{});
  ros2_medkit_fault_manager::FreezeFrameData frame;
  frame.fault_code = "FROZEN";
  frame.data = R"({"/motor/temp":{"data":91.5}})";
  frame.captured_at_ns = reported_ns + 1;
  storage_->store_freeze_frame(frame);

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  capture.on_fault_confirmed(FaultId{"FROZEN", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"FROZEN", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto frames = read_freeze_frames(
      storage_->get_rosbag_file(FaultId{"FROZEN", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(frames.size(), 1u);
  const auto & f = frames[0];
  EXPECT_EQ(f["fault_code"], "FROZEN");
  EXPECT_GE(f["stamp_ns"].get<int64_t>(), reported_ns);
  ASSERT_TRUE(f["fault"].is_object());
  EXPECT_EQ(f["fault"]["severity"], ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR);
  EXPECT_EQ(f["fault"]["description"], "motor overtemp");
  EXPECT_EQ(f["fault"]["reporting_sources"], nlohmann::json::array({"/motor_driver"}));
  EXPECT_EQ(f["freeze_frame"]["/motor/temp"]["data"], 91.5);
  EXPECT_EQ(f["freeze_frame_captured_at_ns"], reported_ns + 1);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFaultWithoutStoredStateStillGetsItsRecordOnTheImmediatePath) {
  // No store row, no freeze-frame, no post-roll: the record is written before the
  // immediate path closes the writer, with the missing parts null.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  auto pub = node_->create_publisher<std_msgs::msg::String>("/freeze_probe", 10);
  publish_for(pub, std::chrono::milliseconds(1200));
  capture.on_fault_confirmed(FaultId{"BARE", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"BARE", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto frames = read_freeze_frames(
      storage_->get_rosbag_file(FaultId{"BARE", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0]["fault_code"], "BARE");
  EXPECT_TRUE(frames[0]["fault"].is_null());
  EXPECT_TRUE(frames[0]["freeze_frame"].is_null());
  EXPECT_TRUE(frames[0]["freeze_frame_captured_at_ns"].is_null());
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AnAttachedFaultGetsItsOwnRecordAndARepeatAddsNone) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.8;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.on_fault_confirmed(FaultId{"FIRST", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"SECOND", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"FIRST", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"SECOND", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"SECOND", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto frames = read_freeze_frames(
      storage_->get_rosbag_file(FaultId{"FIRST", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0]["fault_code"], "FIRST");
  EXPECT_EQ(frames[1]["fault_code"], "SECOND");
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFaultClearedAndConfirmedAgainInTheWindowGetsANewRecord) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = static_cast<double>(scaled(std::chrono::milliseconds(1000)).count()) / 1000.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  const FaultId first = rec("STAYS");
  const FaultId again = rec("COMES_BACK");
  capture.on_fault_confirmed(first);
  capture.on_fault_confirmed(again);
  capture.on_fault_cleared(again);
  capture.on_fault_confirmed(again);
  ASSERT_TRUE(wait_for_row(again, scaled(std::chrono::milliseconds(10000))));

  std::vector<std::string> codes;
  for (const auto & f : read_freeze_frames(storage_->get_rosbag_file(first)->file_path)) {
    codes.push_back(f["fault_code"]);
  }
  EXPECT_EQ(codes, (std::vector<std::string>{"STAYS", "COMES_BACK", "COMES_BACK"}));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ASnapshotThatFinishesInsideTheWindowIsInTheBag) {
  // The snapshot runs beside the recording, so the confirmation record is written
  // without its frame. One capture serves every source of a code.
  const FaultId left{"SAMPLED", "/left"};
  const FaultId right{"SAMPLED", "/right"};
  const FaultId other = rec("NOT_SAMPLED");
  // From an earlier occurrence: the bag gets it with the confirmation, and the new one after.
  store_frame(right, 5);

  auto rosbag_config = create_rosbag_config();
  rosbag_config.wait_for_snapshot = true;
  rosbag_config.duration_after_sec = static_cast<double>(scaled(std::chrono::milliseconds(1000)).count()) / 1000.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  capture.on_fault_confirmed(left);
  capture.on_fault_confirmed(right);
  capture.on_fault_confirmed(other);
  const auto snapshot_done = [&capture]() {
    RosbagCapture::SnapshotRun run(capture, "SAMPLED");
  };
  snapshot_done();  // no new frame yet
  store_frame(left, 7);
  store_frame(right, 7);
  store_frame(other, 7);
  snapshot_done();
  snapshot_done();  // a second source of the same capture
  ASSERT_TRUE(wait_for_row(left, scaled(std::chrono::milliseconds(10000))));
  store_frame(left, 9);
  snapshot_done();  // too late: no recording is open

  std::map<std::string, std::vector<nlohmann::json>> captured_at;
  for (const auto & f : read_freeze_frames(storage_->get_rosbag_file(left)->file_path)) {
    captured_at[f["fault_code"].get<std::string>() + f["owner"].get<std::string>()].push_back(
        f["freeze_frame_captured_at_ns"]);
  }
  using Times = std::vector<nlohmann::json>;
  EXPECT_EQ(captured_at["SAMPLED/left"], (Times{nullptr, 7}));
  EXPECT_EQ(captured_at["SAMPLED/right"], (Times{5, 7}));
  EXPECT_EQ(captured_at[other.fault_code + other.owner], (Times{nullptr}));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ABagWaitsForItsSnapshotAndTheNextFaultKeepsItsHistory) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.wait_for_snapshot = true;
  const auto window = scaled(std::chrono::milliseconds(500));
  rosbag_config.duration_after_sec = static_cast<double>(window.count()) / 1000.0;
  rosbag_config.duration_sec = 60.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  auto pub = node_->create_publisher<std_msgs::msg::String>("/wait_probe", 10);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  const FaultId slow = rec("SLOW_SNAPSHOT");
  const FaultId next = rec("NEXT_FAULT");
  auto first_run = std::make_unique<RosbagCapture::SnapshotRun>(capture, slow.fault_code);
  auto second_run = std::make_unique<RosbagCapture::SnapshotRun>(capture, slow.fault_code);
  RosbagCapture::SnapshotRun unrelated(capture, "UNRELATED");
  capture.on_fault_confirmed(slow);
  spin_for(window * 2);
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(storage_->get_rosbag_file(slow).has_value()) << "the bag did not wait for its snapshot";

  ASSERT_TRUE(deliver(pub, clock, "before_next", std::chrono::milliseconds(5000)));
  capture.on_fault_confirmed(next);
  ASSERT_TRUE(wait_for_row(next, scaled(std::chrono::milliseconds(10000))));
  const auto next_row = storage_->get_rosbag_file(next);
  EXPECT_EQ(bag_strings(*next_row), std::vector<std::string>{"before_next"});

  first_run.reset();
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(storage_->get_rosbag_file(slow).has_value()) << "the bag did not wait for the second snapshot";
  store_frame(slow, 7);
  second_run.reset();
  ASSERT_TRUE(wait_for_row(slow, scaled(std::chrono::milliseconds(10000))));
  const auto row = storage_->get_rosbag_file(slow);
  EXPECT_EQ(frame_times(row->file_path), (std::vector<nlohmann::json>{nullptr, 7}));
  EXPECT_EQ(frame_times(next_row->file_path), std::vector<nlohmann::json>{nullptr});
  EXPECT_LT(row->created_at_ns, next_row->created_at_ns) << "recordings are ordered by the end of their window";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ABagWithoutAWindowWaitsForItsSnapshot) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.wait_for_snapshot = true;
  rosbag_config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  fill_buffer("/no_window_probe");
  const FaultId id = rec("NO_WINDOW");
  auto run = std::make_unique<RosbagCapture::SnapshotRun>(capture, id.fault_code);
  capture.on_fault_confirmed(id);
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(storage_->get_rosbag_file(id).has_value());
  store_frame(id, 7);
  run.reset();
  capture.wait_for_stored_recordings();
  const auto row = storage_->get_rosbag_file(id);
  ASSERT_TRUE(row.has_value());
  EXPECT_EQ(frame_times(row->file_path), (std::vector<nlohmann::json>{nullptr, 7}));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, StopStoresABagThatWaitsForItsSnapshot) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.wait_for_snapshot = true;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  const FaultId id = rec("STOPPED");
  RosbagCapture::SnapshotRun run(capture, id.fault_code);
  capture.on_fault_confirmed(id);
  capture.stop();
  const auto row = storage_->get_rosbag_file(id);
  ASSERT_TRUE(row.has_value());
  EXPECT_EQ(frame_times(row->file_path), std::vector<nlohmann::json>{nullptr});
}

TEST_F(RosbagCaptureIntegrationTest, AFaultClearedWhileItsBagWaitsLeavesNoBag) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.wait_for_snapshot = true;
  rosbag_config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  fill_buffer("/cleared_probe");
  const FaultId id = rec("CLEARED_WAITING");
  auto run = std::make_unique<RosbagCapture::SnapshotRun>(capture, id.fault_code);
  capture.on_fault_confirmed(id);
  const auto bags = [this]() {
    const std::filesystem::directory_iterator entries(temp_dir_);
    return std::count_if(begin(entries), end(entries), [](const auto & entry) {
      return entry.is_directory();
    });
  };
  EXPECT_EQ(bags(), 1);
  capture.on_fault_cleared(id);
  run.reset();
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(storage_->get_rosbag_file(id).has_value());
  EXPECT_EQ(bags(), 0);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, OnlySoManyBagsWaitForASnapshot) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.wait_for_snapshot = true;
  rosbag_config.duration_after_sec = 0.0;
  rosbag_config.duration_sec = 60.0;
  SteppedWallClock clock;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config(), {}, &clock);
  auto pub = node_->create_publisher<std_msgs::msg::String>("/many_probe", 10);
  ASSERT_TRUE(wait_for_subscription(pub, scaled(std::chrono::milliseconds(10000))));
  auto run = std::make_unique<RosbagCapture::SnapshotRun>(capture, "MANY");
  const auto fault = [](size_t i) {
    return FaultId{"MANY", "/source_" + std::to_string(i)};
  };
  const auto stored = [&]() {
    capture.wait_for_stored_recordings();
    std::vector<size_t> rows;
    for (size_t i = 0; i <= RosbagCapture::kMaxWaitingRecordings; ++i) {
      if (storage_->get_rosbag_file(fault(i)).has_value()) {
        rows.push_back(i);
      }
    }
    return rows;
  };
  for (size_t i = 0; i <= RosbagCapture::kMaxWaitingRecordings; ++i) {
    EXPECT_TRUE(stored().empty()) << "before bag " << i;
    ASSERT_TRUE(deliver(pub, clock, "history", std::chrono::milliseconds(5000)));
    capture.on_fault_confirmed(fault(i));
  }
  EXPECT_EQ(stored(), std::vector<size_t>{0}) << "the oldest is closed for the one past the cap";
  run.reset();
  EXPECT_EQ(stored().size(), RosbagCapture::kMaxWaitingRecordings + 1);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFailingFaultReadStillWritesTheRecord) {
  auto failing = std::make_unique<RosbagFaultLookupFailingStorage>();
  auto * failing_storage = failing.get();
  storage_ = std::move(failing);
  ros2_medkit_fault_manager::FreezeFrameData frame;
  frame.fault_code = "UNREAD";
  frame.data = R"({"/t":1})";
  frame.captured_at_ns = 7;
  failing_storage->store_freeze_frame(frame);

  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), failing_storage, rosbag_config, create_snapshot_config());
  capture.start();
  capture.on_fault_confirmed(FaultId{"UNREAD", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"UNREAD", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto frames = read_freeze_frames(
      storage_->get_rosbag_file(FaultId{"UNREAD", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_TRUE(frames[0]["fault"].is_null());
  EXPECT_EQ(frames[0]["freeze_frame"]["/t"], 1);
  capture.stop();
}

// ---------------------------------------------------------------------------
// /medkit/topology: the graph at confirm time and at window end
// ---------------------------------------------------------------------------

namespace {

bool topology_has_node(const nlohmann::json & topology, const std::string & fqn) {
  for (const auto & node : topology["nodes"]) {
    if (node["name"] == fqn) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST_F(RosbagCaptureIntegrationTest, TheTopologyShowsTheGraphAtConfirmAndANodeThatLeftBeforeTheWindowEnd) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 1.5;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  auto pub = node_->create_publisher<std_msgs::msg::String>("/topo_probe_data", 10);
  publish_for(pub, std::chrono::milliseconds(300));

  auto probe = std::make_shared<rclcpp::Node>("topo_probe", "/robot");
  auto probe_pub = probe->create_publisher<std_msgs::msg::String>("/robot/probe_out", 10);
  // The node name and its publisher endpoint reach the graph cache separately;
  // wait until the by-node lookup the snapshot uses lists the topic, or the
  // confirm snapshot can show the node without it.
  auto probe_seen = [&] {
    auto names = node_->get_node_names();
    if (std::find(names.begin(), names.end(), "/robot/topo_probe") == names.end()) {
      return false;
    }
    auto pubs = node_->get_node_graph_interface()->get_publisher_names_and_types_by_node("topo_probe", "/robot");
    return pubs.count("/robot/probe_out") > 0;
  };
  ASSERT_TRUE(medkit_test::wait_until(probe_seen, std::chrono::seconds(5), std::chrono::milliseconds(20)));

  capture.on_fault_confirmed(FaultId{"TOPO", ros2_medkit_fault_manager::kSharedOwner});
  probe_pub.reset();
  probe.reset();
  ASSERT_TRUE(wait_for_row(FaultId{"TOPO", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(10)));

  auto snaps =
      read_json_channel(storage_->get_rosbag_file(FaultId{"TOPO", ros2_medkit_fault_manager::kSharedOwner})->file_path,
                        RosbagCapture::kTopologyTopic);
  ASSERT_EQ(snaps.size(), 2u);
  EXPECT_EQ(snaps[0]["phase"], "confirm");
  EXPECT_EQ(snaps[1]["phase"], "window_end");
  EXPECT_EQ(snaps[0]["fault_code"], "TOPO");
  EXPECT_EQ(snaps[1]["fault_code"], "TOPO");
  EXPECT_LT(snaps[0]["stamp_ns"].get<int64_t>(), snaps[1]["stamp_ns"].get<int64_t>());

  ASSERT_TRUE(topology_has_node(snaps[0], "/robot/topo_probe"));
  for (const auto & node : snaps[0]["nodes"]) {
    if (node["name"] == "/robot/topo_probe") {
      EXPECT_NE(std::find(node["publishers"].begin(), node["publishers"].end(), "/robot/probe_out"),
                node["publishers"].end());
    }
  }
  EXPECT_EQ(snaps[0]["topics"]["/topo_probe_data"], nlohmann::json::array({"std_msgs/msg/String"}));
  EXPECT_FALSE(topology_has_node(snaps[1], "/robot/topo_probe")) << "the node left during the window";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AGraphThatCannotBeReadAtTheWindowEndIsNullNotEmpty) {
  // SIGTERM inside the window: the context is gone when the recording is closed.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 60.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  const FaultId id = rec("STOPPED_IN_WINDOW");
  capture.on_fault_confirmed(id);
  rclcpp::shutdown();
  capture.stop();

  const auto row = storage_->get_rosbag_file(id);
  ASSERT_TRUE(row.has_value());
  const auto snaps = read_json_channel(row->file_path, RosbagCapture::kTopologyTopic);
  ASSERT_EQ(snaps.size(), 2u);
  EXPECT_TRUE(snaps[0]["nodes"].is_array());
  EXPECT_TRUE(snaps[0]["topics"].is_object());
  EXPECT_EQ(snaps[1]["phase"], "window_end");
  EXPECT_TRUE(snaps[1]["nodes"].is_null()) << snaps[1]["nodes"];
  EXPECT_TRUE(snaps[1]["topics"].is_null()) << snaps[1]["topics"];
}

TEST_F(RosbagCaptureIntegrationTest, TheImmediatePathWritesOnlyTheConfirmTopology) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  auto pub = node_->create_publisher<std_msgs::msg::String>("/topo_now", 10);
  publish_for(pub, std::chrono::milliseconds(1200));
  capture.on_fault_confirmed(FaultId{"NOW", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"NOW", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto snaps =
      read_json_channel(storage_->get_rosbag_file(FaultId{"NOW", ros2_medkit_fault_manager::kSharedOwner})->file_path,
                        RosbagCapture::kTopologyTopic);
  ASSERT_EQ(snaps.size(), 1u);
  EXPECT_EQ(snaps[0]["phase"], "confirm");
  EXPECT_TRUE(topology_has_node(snaps[0], node_->get_fully_qualified_name()));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AnAttachedFaultAddsAConfirmTopologyAndTheWindowEndOneNamesTheOwner) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.8;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.on_fault_confirmed(FaultId{"OWNER", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"JOINER", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"OWNER", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"JOINER", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"JOINER", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto snaps =
      read_json_channel(storage_->get_rosbag_file(FaultId{"OWNER", ros2_medkit_fault_manager::kSharedOwner})->file_path,
                        RosbagCapture::kTopologyTopic);
  ASSERT_EQ(snaps.size(), 3u);
  EXPECT_EQ(snaps[0]["fault_code"], "OWNER");
  EXPECT_EQ(snaps[0]["phase"], "confirm");
  EXPECT_EQ(snaps[1]["fault_code"], "JOINER");
  EXPECT_EQ(snaps[1]["phase"], "confirm");
  EXPECT_EQ(snaps[2]["fault_code"], "OWNER");
  EXPECT_EQ(snaps[2]["phase"], "window_end");
  capture.stop();
}

// ---------------------------------------------------------------------------
// /medkit/config: how the recording was made, once per bag
// ---------------------------------------------------------------------------

TEST_F(RosbagCaptureIntegrationTest, EveryBagStartsWithOneConfigRecord) {
  node_->declare_parameter("probe.window_sec", 2.5);
  node_->declare_parameter("probe.names", std::vector<std::string>{"a", "b"});
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.5;
  rosbag_config.topics = "all";
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  auto pub = node_->create_publisher<std_msgs::msg::String>("/config_probe", 10);
  publish_for(pub, std::chrono::milliseconds(300));
  capture.on_fault_confirmed(FaultId{"CONF", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"CONF_ATTACHED", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"CONF_ATTACHED", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));
  const auto bag_path = storage_->get_rosbag_file(FaultId{"CONF", ros2_medkit_fault_manager::kSharedOwner})->file_path;

  auto configs = read_json_channel(bag_path, RosbagCapture::kConfigTopic);
  ASSERT_EQ(configs.size(), 1u) << "one per bag, not one per attached fault";
  const auto & c = configs[0];
  EXPECT_EQ(c["fault_code"], "CONF");
  EXPECT_EQ(c["node"], node_->get_fully_qualified_name());
  EXPECT_FALSE(c["versions"]["ros2_medkit_fault_manager"].get<std::string>().empty());
  EXPECT_TRUE(c["versions"]["rmw"].is_string());
  EXPECT_EQ(c["rosbag"]["topics"], "all");
  EXPECT_EQ(c["rosbag"]["duration_after_sec"], 0.5);
  EXPECT_EQ(c["parameters"]["probe.window_sec"], 2.5);
  EXPECT_EQ(c["parameters"]["probe.names"], nlohmann::json::array({"a", "b"}));

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, APostFaultOnlyBagAlsoGetsItsConfigRecord) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  capture.on_fault_confirmed(FaultId{"EMPTY_CONF", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"EMPTY_CONF", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));
  auto configs = read_json_channel(
      storage_->get_rosbag_file(FaultId{"EMPTY_CONF", ros2_medkit_fault_manager::kSharedOwner})->file_path,
      RosbagCapture::kConfigTopic);
  ASSERT_EQ(configs.size(), 1u);
  EXPECT_EQ(configs[0]["fault_code"], "EMPTY_CONF");
  capture.stop();
}

// ---------------------------------------------------------------------------
// Bounds and secrets of the /medkit/* channels
// ---------------------------------------------------------------------------

TEST_F(RosbagCaptureIntegrationTest, TheReportRingsHoldAtMostMaxCodesAndCutLongDescriptions) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  const std::string long_description(3000, 'x');
  const std::string long_source(3000, 's');
  const size_t codes = RosbagCapture::kMaxReportCodes + 5;
  for (size_t i = 0; i < codes; ++i) {
    capture.record_fault_report("CODE_" + std::to_string(i), true, 1, long_description, long_source);
  }
  const FaultId id = rec("CODE_" + std::to_string(codes - 1));
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, std::chrono::seconds(5)));

  auto events = read_fault_events(storage_->get_rosbag_file(id)->file_path);
  std::set<std::string> seen;
  for (const auto & e : events) {
    seen.insert(e.body["fault_code"].get<std::string>());
    EXPECT_EQ(e.body["description"].get<std::string>().size(), RosbagCapture::kMaxReportDescriptionBytes);
    EXPECT_EQ(e.body["source_id"].get<std::string>().size(), RosbagCapture::kMaxReportSourceIdBytes);
  }
  EXPECT_EQ(seen.size(), RosbagCapture::kMaxReportCodes);
  EXPECT_EQ(seen.count(id.fault_code), 1u) << "the newest code was left out";
  EXPECT_EQ(seen.count("CODE_4"), 0u) << "the codes that reported longest ago make room";
  EXPECT_EQ(seen.count("CODE_5"), 1u);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, TheConfirmingReportIsHeldWhenPassedReportsFillTheCap) {
  // The diagnostic bridge sends a PASSED report for every healthy status.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 60.0;
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  for (size_t i = 0; i < RosbagCapture::kMaxReportCodes; ++i) {
    capture.record_fault_report("OK_" + std::to_string(i), false, 0, "", "/bridge");
  }
  // OK_0 was held first, but it reports again: OK_1 has the oldest last report now.
  capture.record_fault_report("OK_0", false, 0, "", "/bridge");
  const FaultId id = rec("CONFIRMING");
  capture.record_fault_report(id.fault_code, true, 2, "failed", "/motor");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));

  std::set<std::string> seen;
  for (const auto & e : read_fault_events(storage_->get_rosbag_file(id)->file_path)) {
    seen.insert(e.body["fault_code"].get<std::string>());
  }
  EXPECT_EQ(seen.count(id.fault_code), 1u) << "the report that confirmed the fault is not in its bag";
  EXPECT_EQ(seen.count("OK_0"), 1u) << "a code that just reported was dropped";
  EXPECT_EQ(seen.count("OK_1"), 0u);
  EXPECT_EQ(seen.size(), RosbagCapture::kMaxReportCodes);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, PassedReportsAfterTheFailedOnesDoNotPushThemOut) {
  // One DiagnosticArray with the ERROR first and an OK for every other code after it, several times.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 60.0;
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  const FaultId id = rec("ERROR_FIRST");
  constexpr size_t kRounds = 3;
  for (size_t round = 0; round < kRounds; ++round) {
    capture.record_fault_report(id.fault_code, true, 2, "failed", "/bridge");
    for (size_t i = 0; i < RosbagCapture::kMaxReportCodes + 5; ++i) {
      capture.record_fault_report("OK_" + std::to_string(i), false, 0, "", "/bridge");
    }
  }
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));

  size_t failed = 0;
  for (const auto & e : read_fault_events(storage_->get_rosbag_file(id)->file_path)) {
    failed += e.body["fault_code"] == id.fault_code ? 1U : 0U;
  }
  EXPECT_EQ(failed, kRounds) << "PASSED reports of other codes pushed the fault's own reports out";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, APassedReportOfANewCodeDoesNotReplaceAFailedOne) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 60.0;
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  for (size_t i = 0; i < RosbagCapture::kMaxReportCodes; ++i) {
    capture.record_fault_report("BAD_" + std::to_string(i), true, 2, "failed", "/bridge");
  }
  capture.record_fault_report("OK_NEW", false, 0, "", "/bridge");
  const FaultId id = rec("BAD_0");
  capture.on_fault_confirmed(id);
  ASSERT_TRUE(wait_for_row(id, scaled(std::chrono::milliseconds(10000))));

  std::set<std::string> seen;
  for (const auto & e : read_fault_events(storage_->get_rosbag_file(id)->file_path)) {
    seen.insert(e.body["fault_code"].get<std::string>());
  }
  EXPECT_EQ(seen.count("BAD_0"), 1u);
  EXPECT_EQ(seen.count("OK_NEW"), 0u);
  EXPECT_EQ(seen.size(), RosbagCapture::kMaxReportCodes);
  capture.stop();
}

// The caps bound the serialised report, not the raw bytes: a control byte is
// written as \u00XX (6 bytes) and an invalid UTF-8 byte as U+FFFD (3 bytes).
TEST_F(RosbagCaptureIntegrationTest, TheReportCapsBoundTheEscapedJsonAndNeverSplitACharacter) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.record_fault_report("ESCAPED", true, 1, std::string(3000, '\x01'), std::string(3000, '\xff'));
  capture.record_fault_report("WIDE", true, 1,
                              std::string(RosbagCapture::kMaxReportDescriptionBytes - 1, 'x') + "\xc3\xa9", "/src");
  capture.on_fault_confirmed(FaultId{"ESCAPED", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"ESCAPED", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto events = read_fault_events(
      storage_->get_rosbag_file(FaultId{"ESCAPED", ros2_medkit_fault_manager::kSharedOwner})->file_path);
  size_t checked = 0;
  for (const auto & e : events) {
    // dump() re-escapes the string as the bag holds it; minus the two quotes.
    const auto description_bytes = e.body["description"].dump().size() - 2;
    if (e.body["fault_code"] == "ESCAPED") {
      const auto source_bytes = e.body["source_id"].dump().size() - 2;
      EXPECT_LE(description_bytes, RosbagCapture::kMaxReportDescriptionBytes);
      EXPECT_GT(description_bytes, RosbagCapture::kMaxReportDescriptionBytes - 6);
      EXPECT_LE(source_bytes, RosbagCapture::kMaxReportSourceIdBytes);
      EXPECT_GT(source_bytes, RosbagCapture::kMaxReportSourceIdBytes - 3);
      ++checked;
    } else if (e.body["fault_code"] == "WIDE") {
      EXPECT_EQ(e.body["description"].get<std::string>(),
                std::string(RosbagCapture::kMaxReportDescriptionBytes - 1, 'x'))
          << "a two-byte character that does not fit is dropped whole";
      ++checked;
    }
  }
  EXPECT_EQ(checked, 2u);
  capture.stop();
}

// A confirm whose bag cannot open must leave the reports in their rings: the
// next recording that does open still carries them.
TEST_F(RosbagCaptureIntegrationTest, ReportsSurviveABagThatCannotOpen) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 30.0;
  rosbag_config.duration_after_sec = 0.3;
  const auto blocked = temp_dir_ / "blocked_reports_storage";
  {
    std::ofstream f(blocked);
    f << "not a directory";
  }
  rosbag_config.storage_path = blocked.string();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.record_fault_report("HELD", true, 1, "before the failed open", "/src");
  fill_buffer("/reports_open_fail_probe");
  capture.on_fault_confirmed(FaultId{"OPEN_FAIL", ros2_medkit_fault_manager::kSharedOwner});
  spin_for(std::chrono::milliseconds(600));
  ASSERT_FALSE(storage_->get_rosbag_file(FaultId{"OPEN_FAIL", ros2_medkit_fault_manager::kSharedOwner}).has_value());

  std::filesystem::remove(blocked);
  std::filesystem::create_directories(blocked);
  capture.on_fault_confirmed(FaultId{"RECOVERED", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"RECOVERED", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(8)));

  size_t held = 0;
  for (const auto & e : read_fault_events(
           storage_->get_rosbag_file(FaultId{"RECOVERED", ros2_medkit_fault_manager::kSharedOwner})->file_path)) {
    held += e.body["fault_code"] == "HELD" ? 1 : 0;
  }
  EXPECT_EQ(held, 1u) << "the failed open dropped the reports it had taken";
  capture.stop();
}

// Codes whose reports aged out of the window free their places under the cap: a
// new code is held even though kMaxReportCodes codes reported before the window.
TEST_F(RosbagCaptureIntegrationTest, AgedOutCodesDoNotBlockNewCodesAtTheCap) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 0.2;
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  for (size_t i = 0; i < RosbagCapture::kMaxReportCodes; ++i) {
    capture.record_fault_report("OLD_" + std::to_string(i), true, 1, "old", "/old");
  }
  // Waits out the 0.2 s report window under test. The aging reads the steady clock
  // and no state signals it, so the passing time is the condition itself.
  // nosemgrep: medkit-test-sleep-cpp -- lets the configured 0.2 s window elapse, not a wait for a state
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  capture.record_fault_report("NEW", true, 1, "new", "/new");
  capture.on_fault_confirmed(FaultId{"NEW", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"NEW", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  std::set<std::string> seen;
  for (const auto & e : read_fault_events(
           storage_->get_rosbag_file(FaultId{"NEW", ros2_medkit_fault_manager::kSharedOwner})->file_path)) {
    seen.insert(e.body["fault_code"].get<std::string>());
  }
  EXPECT_EQ(seen.count("NEW"), 1u) << "aged-out codes kept the new code out of the report window";
  EXPECT_EQ(seen.size(), 1u) << "aged-out reports were written to the bag";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFaultPastTheAttachCapGetsItsRecordsOnceNotPerRepeat) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 2.0;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();

  capture.on_fault_confirmed(FaultId{"OWNER_CAP", ros2_medkit_fault_manager::kSharedOwner});
  for (size_t i = 0; i < RosbagCapture::kMaxAttachedFaults; ++i) {
    capture.on_fault_confirmed(FaultId{"ATT_" + std::to_string(i), ros2_medkit_fault_manager::kSharedOwner});
  }
  capture.on_fault_confirmed(FaultId{"OVER", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"OVER", ros2_medkit_fault_manager::kSharedOwner});
  capture.on_fault_confirmed(FaultId{"OVER", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"OWNER_CAP", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(10)));

  const auto bag = storage_->get_rosbag_file(FaultId{"OWNER_CAP", ros2_medkit_fault_manager::kSharedOwner})->file_path;
  size_t frames = 0;
  for (const auto & f : read_freeze_frames(bag)) {
    frames += f["fault_code"] == "OVER" ? 1 : 0;
  }
  size_t snaps = 0;
  for (const auto & t : read_json_channel(bag, RosbagCapture::kTopologyTopic)) {
    snaps += (t["fault_code"] == "OVER" && t["phase"] == "confirm") ? 1 : 0;
  }
  EXPECT_EQ(frames, 1u);
  EXPECT_EQ(snaps, 1u);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, TheConfigRecordNamesCredentialsButNeverWritesThem) {
  node_->declare_parameter("database_url", std::string("postgresql://medkit:S3cretPW@db/medkit"));
  node_->declare_parameter("probe.api_token", std::string("tok-S3cretPW"));
  node_->declare_parameter("probe.plain", std::string("visible"));
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, create_snapshot_config());
  capture.start();
  capture.on_fault_confirmed(FaultId{"SECRET", ros2_medkit_fault_manager::kSharedOwner});
  ASSERT_TRUE(wait_for_row(FaultId{"SECRET", ros2_medkit_fault_manager::kSharedOwner}, std::chrono::seconds(5)));

  auto configs = read_json_channel(
      storage_->get_rosbag_file(FaultId{"SECRET", ros2_medkit_fault_manager::kSharedOwner})->file_path,
      RosbagCapture::kConfigTopic);
  ASSERT_EQ(configs.size(), 1u);
  EXPECT_EQ(configs[0]["parameters"]["database_url"], "***");
  EXPECT_EQ(configs[0]["parameters"]["probe.api_token"], "***");
  EXPECT_EQ(configs[0]["parameters"]["probe.plain"], "visible");
  EXPECT_EQ(configs[0].dump().find("S3cretPW"), std::string::npos);
  capture.stop();
}
