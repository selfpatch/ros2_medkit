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
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include <rosbag2_storage/bag_metadata.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "retention_worker_test_access.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/recording_manifest.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_served_size.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/rosbag_capture.hpp"
#include "ros2_medkit_fault_manager/snapshot_capture.hpp"
#include "ros2_medkit_fault_manager/sqlite_fault_storage.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"
#include "test_log_sink.hpp"
#include "test_rosbag_rows.hpp"

using ros2_medkit_fault_manager::FaultStorage;
using ros2_medkit_fault_manager::InMemoryFaultStorage;
using ros2_medkit_fault_manager::RetentionWorker;
using ros2_medkit_fault_manager::RetentionWorkerTestAccess;
using ros2_medkit_fault_manager::RosbagApplyResult;
using ros2_medkit_fault_manager::RosbagCapture;
using ros2_medkit_fault_manager::RosbagChangeSet;
using ros2_medkit_fault_manager::RosbagConfig;
using ros2_medkit_fault_manager::RosbagFileInfo;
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

}  // namespace

class RosbagCaptureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_rosbag_capture_node");
    storage_ = std::make_unique<InMemoryFaultStorage>();

    // Each case needs its own root: a killed or concurrent test process must
    // never leave an isolation intent or bag for a later case to consume.
    auto pattern = (std::filesystem::temp_directory_path() / "rosbag_capture_test_XXXXXX").string();
    auto * created = ::mkdtemp(pattern.data());
    ASSERT_NE(created, nullptr);
    temp_dir_ = created;
  }

  void TearDown() override {
    node_.reset();
    storage_.reset();
    rclcpp::shutdown();

    // Clean up temp directory
    std::error_code ec;
    std::filesystem::remove_all(temp_dir_, ec);
  }

  void finish_evictions(const std::vector<std::string> & paths) {
    expect_unlinkable(paths);
    for (const auto & path : paths) {
      std::filesystem::remove_all(path);
      storage_->finish_rosbag_removal(path, "");
    }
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

  ros2_medkit_fault_manager::RosbagFileInfo unstored_row(const std::string & path, const std::string & code) {
    ros2_medkit_fault_manager::RosbagFileInfo row;
    row.fault_code = code;
    row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
    row.file_path = path;
    row.format = "mcap";
    return row;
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
  EXPECT_NO_THROW(capture.on_fault_prefailed("TEST_FAULT"));
}

TEST_F(RosbagCaptureTest, OnFaultConfirmedWhileDisabled) {
  auto rosbag_config = create_rosbag_config(false);
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // Should not throw when disabled
  EXPECT_NO_THROW(capture.on_fault_confirmed("TEST_FAULT"));
}

TEST_F(RosbagCaptureTest, OnFaultClearedWhileDisabled) {
  auto rosbag_config = create_rosbag_config(false);
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  // Should not throw when disabled
  EXPECT_NO_THROW(capture.on_fault_cleared("TEST_FAULT"));
}

TEST_F(RosbagCaptureTest, OnFaultPrefailedStartsLazyCapture) {
  auto rosbag_config = create_rosbag_config();
  rosbag_config.lazy_start = true;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  EXPECT_FALSE(capture.is_running());
  capture.on_fault_prefailed("TEST_FAULT");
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
  solo.file_path = solo_path;
  solo.format = "mcap";
  solo.duration_sec = 5.0;
  solo.size_bytes = 600;
  solo.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {solo});

  ASSERT_EQ(storage_->get_total_rosbag_storage_bytes(), 1600u);

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(1000);
  finish_evictions(evicted);

  // The oldest bag goes as a unit, taking all three of its rows with it, and the
  // freed bytes match what actually left the disk.
  EXPECT_EQ(evicted, std::vector<std::string>{shared_path});
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 600u);
  EXPECT_TRUE(listed(evicted, shared_path));
  EXPECT_FALSE(storage_->get_rosbag_file("ROOT_CAUSE").has_value());
  EXPECT_FALSE(storage_->get_rosbag_file("CORRELATED_A").has_value());
  EXPECT_FALSE(storage_->get_rosbag_file("CORRELATED_B").has_value());

  // The newer bag fits under the quota and must survive.
  EXPECT_TRUE(storage_->get_rosbag_file("UNRELATED").has_value());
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
  shared.size_bytes = 500;
  seed_rosbag_rows(*storage_, {shared});
  shared.fault_code = "CORRELATED_A";
  shared.size_bytes = 400;
  seed_rosbag_rows(*storage_, {shared});

  ros2_medkit_fault_manager::RosbagFileInfo solo;
  solo.fault_code = "UNRELATED";
  solo.file_path = solo_path;
  solo.format = "mcap";
  solo.duration_sec = 5.0;
  solo.size_bytes = 400;
  solo.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {solo});

  ASSERT_EQ(storage_->get_total_rosbag_storage_bytes(), 900u);

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(300);
  finish_evictions(evicted);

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
  older.file_path = older_path;
  older.format = "mcap";
  older.size_bytes = 300;
  older.created_at_ns = 1000;
  seed_rosbag_rows(*storage_, {older});

  ros2_medkit_fault_manager::RosbagFileInfo newest;
  newest.fault_code = "NEWEST";
  newest.file_path = newest_path;
  newest.format = "mcap";
  newest.size_bytes = 2000;
  newest.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {newest});

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(1000, "fault_NEWEST_2000");
  finish_evictions(evicted);

  EXPECT_EQ(evicted, std::vector<std::string>{older_path});
  EXPECT_TRUE(listed(evicted, older_path));
  EXPECT_FALSE(listed(evicted, newest_path));
  ASSERT_TRUE(storage_->get_rosbag_file("NEWEST").has_value());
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
  kept.file_path = kept_path;
  kept.format = "mcap";
  kept.size_bytes = 900;
  kept.created_at_ns = 1000;
  seed_rosbag_rows(*storage_, {kept});

  ros2_medkit_fault_manager::RosbagFileInfo later;
  later.fault_code = "LATER";
  later.file_path = later_path;
  later.format = "mcap";
  later.size_bytes = 900;
  later.created_at_ns = 2000;
  seed_rosbag_rows(*storage_, {later});

  RosbagRetention retention(*storage_, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  auto evicted = retention.evict_over_quota(1000, "fault_KEPT_1000");
  finish_evictions(evicted);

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

TEST_F(RosbagCaptureTest, PendingMetadataReservesAPathWhoseDirectoryIsGone) {
  constexpr int64_t kTimestampMs = 1785441426087;
  InMemoryFaultStorage storage;
  ros2_medkit_fault_manager::RosbagFileInfo pending;
  pending.fault_code = "PENDING";
  pending.file_path = (temp_dir_ / "fault_PENDING_1785441426087").string();
  pending.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(pending.file_path);
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(pending);
  storage.apply_rosbag_changes(changes);

  const auto claimed = RosbagCapture::claim_bag_path(temp_dir_.string(), "PENDING", kTimestampMs, &storage);
  ASSERT_TRUE(claimed.has_value());
  EXPECT_EQ(*claimed, (temp_dir_ / "fault_PENDING_1785441426088").string());
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  RosbagCapture::release_bag_path_claim(*claimed);
}

TEST_F(RosbagCaptureTest, PendingBacklogChecksOnlyEachClaimedPath) {
  class CountingStorage : public InMemoryFaultStorage {
   public:
    ros2_medkit_fault_manager::RosbagInventory rosbag_inventory() const override {
      ++inventory_reads;
      return InMemoryFaultStorage::rosbag_inventory();
    }
    std::vector<RosbagFileInfo> get_pending_rosbag_removals() const override {
      ++pending_inventory_reads;
      return InMemoryFaultStorage::get_pending_rosbag_removals();
    }
    std::optional<RosbagFileInfo> get_pending_rosbag_removal(const std::string & path) const override {
      ++path_reads;
      return InMemoryFaultStorage::get_pending_rosbag_removal(path);
    }
    mutable size_t inventory_reads{0};
    mutable size_t pending_inventory_reads{0};
    mutable size_t path_reads{0};
  } storage;
  constexpr int64_t kTimestampMs = 1785441426087;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  for (int attempt = 0; attempt < 25; ++attempt) {
    RosbagFileInfo pending;
    pending.fault_code = "BACKLOG";
    pending.file_path = (temp_dir_ / ("fault_BACKLOG_" + std::to_string(kTimestampMs + attempt))).string();
    pending.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(pending.file_path);
    changes.pending_insert.push_back(pending);
  }
  storage.apply_rosbag_changes(changes);
  storage.inventory_reads = 0;
  storage.pending_inventory_reads = 0;
  storage.path_reads = 0;

  const auto claimed = RosbagCapture::claim_bag_path(temp_dir_.string(), "BACKLOG", kTimestampMs, &storage);
  ASSERT_TRUE(claimed);
  EXPECT_EQ(*claimed, (temp_dir_ / "fault_BACKLOG_1785441426112").string());
  EXPECT_EQ(storage.inventory_reads, 0u);
  EXPECT_EQ(storage.pending_inventory_reads, 0u);
  EXPECT_EQ(storage.path_reads, 26u);
  RosbagCapture::release_bag_path_claim(*claimed);
}

TEST_F(RosbagCaptureTest, UnstoredJournalReservesAPathWhoseDirectoryIsGone) {
  constexpr int64_t kTimestampMs = 1785441426087;
  const auto original = (temp_dir_ / "fault_UNSTORED_1785441426087").string();
  const auto marker = original + RetentionWorker::kUnstoredJournalSuffix;
  std::ofstream(marker) << "recovery pending";

  const auto claimed = RosbagCapture::claim_bag_path(temp_dir_.string(), "UNSTORED", kTimestampMs);
  ASSERT_TRUE(claimed.has_value());
  EXPECT_EQ(*claimed, (temp_dir_ / "fault_UNSTORED_1785441426088").string());
  EXPECT_TRUE(std::filesystem::exists(marker));
  RosbagCapture::release_bag_path_claim(*claimed);
}

TEST_F(RosbagCaptureTest, LongestFaultCodeCanClaimAPathAndPublishItsJournal) {
  const std::string code(256, 'F');
  const auto claimed = RosbagCapture::claim_bag_path(temp_dir_.string(), code, 1785441426087, storage_.get());
  ASSERT_TRUE(claimed.has_value());
  ASSERT_TRUE(std::filesystem::create_directory(*claimed));
  std::ofstream(std::filesystem::path(*claimed) / "data") << "untracked bytes";
  RetentionWorker worker(test_log_sink(), "long_code_journal", RetentionWorker::Mode::kInline, storage_.get());
  worker.remember_directory(*claimed, true);
  ros2_medkit_fault_manager::RosbagFileInfo bag;
  bag.fault_code = code;
  bag.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(*claimed);
  bag.file_path = *claimed;
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
  EXPECT_TRUE(std::filesystem::exists(*claimed + RetentionWorker::kUnstoredJournalSuffix));
  std::filesystem::remove(*claimed + RetentionWorker::kUnstoredJournalSuffix);
  RosbagCapture::release_bag_path_claim(*claimed);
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

// Clock arithmetic behind the recording's monotonic origin. Driven directly because
// nothing acting on a RosbagCapture can produce a wall-clock step, and without one the
// bound never engages: a buffered message is always younger than the capture itself.

TEST_F(RosbagCaptureTest, BufferedHistoryIsTheAgeOfTheOldestMessage) {
  const int64_t started = 1'000'000'000;
  const int64_t now_steady = started + 10'000'000'000;  // capture alive for 10s
  const int64_t now_wall = 5'000'000'000'000;
  const int64_t oldest = now_wall - 2'000'000'000;  // 2s of history, well inside 10s

  EXPECT_EQ(RosbagCapture::bounded_history_ns(now_wall, oldest, now_steady, started), 2'000'000'000);
}

TEST_F(RosbagCaptureTest, AForwardClockStepCannotBuyMoreHistoryThanTheCaptureHasLived) {
  // NTP or a resumed VM moves the wall clock an hour forward between buffering a
  // message and flushing it. The message is seconds old; only the step says otherwise.
  const int64_t started = 1'000'000'000;
  const int64_t now_steady = started + 5'000'000'000;  // capture alive for 5s
  const int64_t oldest = 5'000'000'000'000;
  const int64_t now_wall = oldest + 3'600'000'000'000;  // +1h

  EXPECT_EQ(RosbagCapture::bounded_history_ns(now_wall, oldest, now_steady, started), 5'000'000'000);
}

TEST_F(RosbagCaptureTest, ABackwardClockStepReportsNoHistoryRatherThanNegative) {
  const int64_t started = 1'000'000'000;
  const int64_t now_steady = started + 5'000'000'000;
  const int64_t oldest = 5'000'000'000'000;
  const int64_t now_wall = oldest - 220'000'000;  // the 220ms backwards step seen here

  EXPECT_EQ(RosbagCapture::bounded_history_ns(now_wall, oldest, now_steady, started), 0);
}

TEST_F(RosbagCaptureTest, TheDerivedOriginStaysPositiveOnALowUptimeMachine) {
  // The failure this bound exists for: on a target whose clock is set by NTP shortly
  // after boot, an unbounded history exceeds the monotonic clock's own value and the
  // origin goes non-positive - which span_sec_since() reads as "never started" and
  // reports as a duration of zero, for a bag holding a full pre-roll.
  const int64_t started = 2'000'000'000;             // 2s after boot
  const int64_t now_steady = started + 500'000'000;  // 2.5s of uptime
  const int64_t oldest = 100'000'000'000;
  const int64_t now_wall = oldest + 86'400'000'000'000;  // a day forward

  const int64_t history = RosbagCapture::bounded_history_ns(now_wall, oldest, now_steady, started);
  EXPECT_GT(now_steady - history, 0) << "the recording's origin is non-positive, so its duration reports as zero";
}

TEST_F(RosbagCaptureTest, TheHistoryBoundHoldsForClockValuesFarApart) {
  // A public entry point taking two clocks it does not control. The pair below would
  // overflow a signed subtraction, which is undefined - the result has to stay inside
  // the bound rather than becoming whatever the compiler makes of it.
  const int64_t started = 1'000'000'000;
  const int64_t now_steady = started + 5'000'000'000;

  EXPECT_EQ(RosbagCapture::bounded_history_ns(std::numeric_limits<int64_t>::max(), std::numeric_limits<int64_t>::min(),
                                              now_steady, started),
            5'000'000'000);
  EXPECT_EQ(RosbagCapture::bounded_history_ns(std::numeric_limits<int64_t>::min(), std::numeric_limits<int64_t>::max(),
                                              now_steady, started),
            0);
  // An uptime that would itself overflow must not turn into a negative upper bound.
  EXPECT_GE(RosbagCapture::bounded_history_ns(5'000'000'000, 0, std::numeric_limits<int64_t>::max(),
                                              std::numeric_limits<int64_t>::min()),
            0);
}

TEST_F(RosbagCaptureTest, NoStartTimeYieldsNoClaimedHistory) {
  // capture_started_at_ns_ is zero until start() runs. Unreachable through the class,
  // because a message cannot be buffered before then, but the static says nothing
  // about its callers, so the answer has to be the conservative one.
  const int64_t now_steady = 5'000'000'000;
  EXPECT_EQ(RosbagCapture::bounded_history_ns(9'000'000'000, 1'000'000'000, now_steady, 0), now_steady);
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

/// A pending insert that either definitely rolls back or commits without an answer.
class PendingStageOutcomeStorage : public InMemoryFaultStorage {
 public:
  explicit PendingStageOutcomeStorage(bool commit_in_doubt) : commit_in_doubt_(commit_in_doubt) {
  }

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (changes.pending_insert.empty()) {
      return InMemoryFaultStorage::apply_rosbag_changes(changes);
    }
    ++stage_attempts;
    if (commit_in_doubt_) {
      InMemoryFaultStorage::apply_rosbag_changes(changes);
      throw ros2_medkit_fault_manager::RosbagCommitInDoubt("pending insert response lost");
    }
    throw std::runtime_error("pending insert rejected");
  }

  size_t stage_attempts{0};

 private:
  bool commit_in_doubt_;
};

/// Storage whose metadata writes SUCCEED and whose quota sweep then fails, the way
/// a busy or full SQLite database does on the eviction transaction's BEGIN IMMEDIATE.
/// The distinction from the double above is the whole point: by the time the sweep
/// runs, the insert has committed, so the rows of the finished recording are durable
/// and the bag they name must survive the failure.
class RosbagQuotaSweepFailingStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (changes.remove.empty() && changes.remove_recordings.empty()) {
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
  std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const override {
    ++lookups;
    return InMemoryFaultStorage::get_fault(fault_code);
  }

  mutable size_t lookups = 0;
};

/// Storage that cannot read faults, as the PostgreSQL backend does while its server is down.
class RosbagFaultLookupFailingStorage : public InMemoryFaultStorage {
 public:
  std::optional<fd::FaultRecord> get_fault(const std::string & /*fault_code*/) const override {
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
    if (!changes.remove.empty() && fail_quarantine_once.exchange(false)) {
      throw std::runtime_error("quarantine temporarily unavailable");
    }
    if (!changes.insert.empty() || !changes.pending_insert.empty()) {
      std::unique_lock<std::mutex> lock(gate_mutex);
      bag_path = changes.insert.empty() ? changes.pending_insert.front().file_path : changes.insert.front().file_path;
      entered = true;
      gate_cv.notify_all();
      gate_cv.wait_for(lock, std::chrono::seconds(30), [this]() {
        return released;
      });
      if (fail_on_release && (!fail_live_only || !changes.insert.empty())) {
        throw std::runtime_error("metadata store unavailable");
      }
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
  std::atomic<bool> fail_quarantine_once{false};
  std::condition_variable gate_cv;
  bool entered = false;
  bool released = false;
  bool fail_on_release = false;
  bool fail_live_only = false;
  std::string bag_path;
};

/// Hold an older quota victim after the incoming row commits, so a clear can
/// release the incoming bag while the store is outside the retention lock.
class GatedQuotaVictimStorage : public InMemoryFaultStorage {
 public:
  bool verify_rosbag_publication(const std::string & path, const std::string & directory_identity) override {
    ++publication_verifications;
    return InMemoryFaultStorage::verify_rosbag_publication(path, directory_identity);
  }

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (std::any_of(changes.remove.begin(), changes.remove.end(), [](const auto & link) {
          return link.fault_code == "QUOTA_VICTIM";
        })) {
      std::unique_lock<std::mutex> lock(gate_mutex);
      entered = true;
      gate_cv.notify_all();
      gate_cv.wait_for(lock, std::chrono::seconds(30), [this]() {
        return released;
      });
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }

  bool wait_entered(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(gate_mutex);
    return gate_cv.wait_for(lock, timeout, [this]() {
      return entered;
    });
  }

  void release() {
    std::lock_guard<std::mutex> lock(gate_mutex);
    released = true;
    gate_cv.notify_all();
  }

  std::atomic<int> publication_verifications{0};

 private:
  std::mutex gate_mutex;
  std::condition_variable gate_cv;
  bool entered{false};
  bool released{false};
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
  bool wait_for_row(const FaultStorage & storage, const std::string & fault_code, std::chrono::milliseconds timeout) {
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (storage.get_rosbag_file(fault_code).has_value()) {
        return true;
      }
      spin_for(std::chrono::milliseconds(100));
    }
    return false;
  }

  bool wait_for_row(const std::string & fault_code, std::chrono::milliseconds timeout) {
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
  capture.on_fault_prefailed("TEST_FAULT_001");

  // Let some time pass
  spin_for(std::chrono::milliseconds(100));

  capture.on_fault_confirmed("TEST_FAULT_001");

  // Wait for post-fault timer
  spin_for(std::chrono::milliseconds(300));

  // Clear the fault
  capture.on_fault_cleared("TEST_FAULT_001");

  // Stop capture
  capture.stop();
  EXPECT_FALSE(capture.is_running());
}

TEST_F(RosbagCaptureIntegrationTest, FailedWriterOpenLeavesAReplacementDirectoryUntouched) {
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), config, create_snapshot_config());
  std::string foreign_path;
  capture.set_before_writer_open_hook_for_test([&](const std::string & path) {
    foreign_path = path;
    if (!std::filesystem::create_directory(path)) {
      throw std::runtime_error("replacement directory could not be created");
    }
    std::ofstream(std::filesystem::path(path) / "sentinel") << "foreign recording";
    throw std::runtime_error("simulated writer open failure after path replacement");
  });
  capture.start();
  fill_buffer("/failed_open_replacement");
  capture.on_fault_confirmed("FAILED_OPEN_REPLACEMENT");
  capture.wait_for_stored_recordings();

  ASSERT_FALSE(foreign_path.empty()) << "the writer-open failure was not exercised";
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(foreign_path) / "sentinel"));
  EXPECT_FALSE(storage_->get_rosbag_file("FAILED_OPEN_REPLACEMENT").has_value());
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FailedWriterOpenDoesNotDiscardAPreviousBinding) {
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.0;
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "capture_identity", RetentionWorker::Mode::kInline,
                                                  storage_.get());
  auto retention =
      std::make_shared<RosbagRetention>(*storage_, RosbagRetentionLimits{}, test_log_sink(), "capture_identity");
  RosbagCapture capture(node_.get(), storage_.get(), config, create_snapshot_config(), retention, worker);
  std::string foreign_path;
  capture.set_before_writer_open_hook_for_test([&](const std::string & path) {
    foreign_path = path;
    if (!std::filesystem::create_directory(path) || !worker->remember_directory(path, true)) {
      throw std::runtime_error("previous directory could not be bound");
    }
    std::filesystem::rename(path, path + ".previous");
    if (!std::filesystem::create_directory(path)) {
      throw std::runtime_error("replacement directory could not be created");
    }
    std::ofstream(std::filesystem::path(path) / "sentinel") << "foreign recording";
    throw std::runtime_error("writer failed before binding the replacement");
  });
  capture.start();
  fill_buffer("/failed_open_prior_binding");
  capture.on_fault_confirmed("FAILED_OPEN_PRIOR_BINDING");
  capture.wait_for_stored_recordings();

  ASSERT_FALSE(foreign_path.empty());
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(foreign_path) / "sentinel"));
  EXPECT_TRUE(std::filesystem::is_directory(foreign_path + ".previous"));
  EXPECT_TRUE(storage_->get_pending_rosbag_removals().empty()) << "a failed open staged an unrelated recording";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FailedParentDescriptorDuringCaptureStagesPartialBag) {
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.0;
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "capture_identity", RetentionWorker::Mode::kInline,
                                                  storage_.get());
  auto retention =
      std::make_shared<RosbagRetention>(*storage_, RosbagRetentionLimits{}, test_log_sink(), "capture_identity");
  RosbagCapture capture(node_.get(), storage_.get(), config, create_snapshot_config(), retention, worker);
  std::string bag_path;
  bool attempted = false;
  capture.set_before_writer_open_hook_for_test([&](const std::string & path) {
    bag_path = path;
  });
  RetentionWorkerTestAccess::before_capture_parent_dup(*worker, [&]() {
    attempted = true;
    throw std::runtime_error("parent descriptor unavailable");
  });

  capture.start();
  fill_buffer("/failed_parent_descriptor");
  capture.on_fault_confirmed("FAILED_PARENT_DESCRIPTOR");
  capture.wait_for_stored_recordings();

  ASSERT_TRUE(attempted);
  ASSERT_FALSE(bag_path.empty());
  const auto pending = storage_->get_pending_rosbag_removals();
  const bool charged = std::any_of(pending.begin(), pending.end(), [&](const RosbagFileInfo & row) {
    return row.file_path == bag_path && !row.removal_progress.empty();
  });
  EXPECT_TRUE(!std::filesystem::exists(bag_path) || charged) << "the partial bag was left unaccounted";
  capture.stop();
}

TEST_F(RosbagCaptureTest, FailedParentDescriptorDoesNotReplacePreviousDirectoryIdentity) {
  const auto root = temp_dir_ / "recording_root";
  const auto path = (root / "recording").string();
  ASSERT_TRUE(std::filesystem::create_directories(path));
  RetentionWorker worker(test_log_sink(), "capture_identity", RetentionWorker::Mode::kInline, storage_.get());
  ASSERT_TRUE(worker.remember_directory(path, true));
  const auto original = worker.remembered_directory_id(path);
  ASSERT_TRUE(original.has_value());

  std::filesystem::rename(root, root.string() + ".original");
  ASSERT_TRUE(std::filesystem::create_directories(path));
  bool attempted = false;
  RetentionWorkerTestAccess::before_capture_parent_dup(worker, [&]() {
    attempted = true;
    throw std::runtime_error("parent descriptor unavailable");
  });
  EXPECT_FALSE(worker.remember_directory(path, true));
  EXPECT_TRUE(attempted);
  EXPECT_EQ(worker.remembered_directory_id(path), original);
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
  capture.on_fault_confirmed("KEEPS_HISTORY");

  ASSERT_FALSE(storage.get_rosbag_files("KEEPS_HISTORY").empty()) << "nothing was recorded to keep";
  const auto before = storage.get_rosbag_files("KEEPS_HISTORY").size();

  capture.on_fault_cleared("KEEPS_HISTORY");

  EXPECT_EQ(storage.get_rosbag_files("KEEPS_HISTORY").size(), before)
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
  storage.report_fault_event("ACK_MID_ROLL", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                             "mid roll", "/node", clock.now().nanoseconds(),
                             ros2_medkit_fault_manager::DebounceConfig{});

  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &storage, rosbag_config, snapshot_config);
  capture.start();
  fill_buffer("/ack_mid_roll_probe");
  capture.on_fault_confirmed("ACK_MID_ROLL");

  // The acknowledgement arrives while the post-fault window still runs, so the
  // store reports the fault as CLEARED by the time finalize asks.
  ASSERT_TRUE(storage.clear_fault("ACK_MID_ROLL"));
  capture.on_fault_cleared("ACK_MID_ROLL");

  EXPECT_TRUE(wait_for_row(storage, "ACK_MID_ROLL", std::chrono::milliseconds(8000)));
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage.get_rosbag_files("ACK_MID_ROLL").empty())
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
  capture.on_fault_confirmed("CLEANED_UP");
  spin_for(std::chrono::milliseconds(300));

  ASSERT_FALSE(storage.get_rosbag_files("CLEANED_UP").empty());

  capture.on_fault_cleared("CLEANED_UP");

  EXPECT_TRUE(storage.get_rosbag_files("CLEANED_UP").empty()) << "auto_cleanup stopped working at the default cap";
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
  capture.on_fault_prefailed("FAULT_A");
  spin_for(std::chrono::milliseconds(50));

  capture.on_fault_prefailed("FAULT_B");
  spin_for(std::chrono::milliseconds(50));

  capture.on_fault_confirmed("FAULT_A");
  spin_for(std::chrono::milliseconds(50));

  capture.on_fault_confirmed("FAULT_B");
  spin_for(std::chrono::milliseconds(200));

  capture.stop();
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
  capture.on_fault_confirmed("STORE_OFF_EXECUTOR");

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
  EXPECT_FALSE(gated.get_rosbag_file("STORE_OFF_EXECUTOR").has_value());

  gated.release();
  capture.wait_for_stored_recordings();
  auto row = gated.get_rosbag_file("STORE_OFF_EXECUTOR");
  ASSERT_TRUE(row.has_value());
  EXPECT_EQ(row->file_path, bag_path);
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, ClosedPostRollOnUnavailableVolumeKeepsChargeUntilRecovery) {
  GatedMetadataStorage gated;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/unavailable_volume_probe");
  capture.on_fault_confirmed("FIRST_STORED");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(1)));

  fill_buffer("/unavailable_volume_probe");
  capture.on_fault_confirmed("SECOND_LOST");
  spin_for(std::chrono::milliseconds(700));
  std::filesystem::path second_path;
  for (const auto & entry : std::filesystem::directory_iterator(temp_dir_)) {
    if (entry.is_directory() && entry.path().filename().string().find("SECOND_LOST") != std::string::npos) {
      second_path = entry.path();
      break;
    }
  }
  if (second_path.empty()) {
    gated.release();
    FAIL() << "the second post-roll writer did not create its bag";
  }
  ASSERT_TRUE(std::filesystem::exists(second_path / "metadata.yaml"))
      << "the post-roll writer must have closed before the volume disappears";

  const auto hidden_root = temp_dir_.string() + ".unmounted";
  std::filesystem::rename(temp_dir_, hidden_root);
  std::filesystem::create_directory(temp_dir_);
  gated.release();
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(gated.get_rosbag_file("SECOND_LOST").has_value());
  const auto pending = gated.get_pending_rosbag_removals();
  const auto charged = std::find_if(pending.begin(), pending.end(), [&](const auto & row) {
    return row.file_path == second_path.string();
  });
  EXPECT_NE(charged, pending.end()) << "the unavailable recording must keep a pending charge";
  if (charged != pending.end()) {
    EXPECT_GE(charged->size_bytes, 50u * 1024u * 1024u);
  }
  capture.stop();
  std::filesystem::remove(temp_dir_);
  std::filesystem::rename(hidden_root, temp_dir_);
  // The fault manager's startup inventory passes persisted pending rows to a
  // fresh retention worker after the original storage directory returns.
  RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &gated);
  ASSERT_TRUE(restarted.recover_unstored(temp_dir_.string()));
  for (const auto & row : gated.get_pending_rosbag_removals()) {
    restarted.remove_recording({row.file_path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry,
                                row.removal_progress});
  }
  EXPECT_FALSE(std::filesystem::exists(second_path));
  const auto remaining = gated.get_pending_rosbag_removals();
  EXPECT_TRUE(std::none_of(remaining.begin(), remaining.end(), [&](const auto & row) {
    return row.file_path == second_path.string();
  })) << "the returned original volume should permit cleanup";
}

TEST_F(RosbagCaptureIntegrationTest, ReplacementWhileMetadataWaitsIsNeverPublished) {
  GatedMetadataStorage gated;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/replacement_during_store");
  capture.on_fault_confirmed("WAITING_STORE");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(1)));
  std::string bag_path;
  {
    std::lock_guard<std::mutex> lock(gated.gate_mutex);
    bag_path = gated.bag_path;
  }
  const auto hidden = bag_path + ".original";
  std::filesystem::rename(bag_path, hidden);
  std::filesystem::create_directory(bag_path);
  const auto sentinel = std::filesystem::path(bag_path) / "replacement";
  std::ofstream(sentinel) << "keep";
  gated.release();
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(gated.get_rosbag_file("WAITING_STORE").has_value());
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  const auto pending = gated.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().file_path, bag_path);
  ASSERT_FALSE(pending.front().directory_identity.empty());
  capture.stop();
  std::filesystem::remove_all(bag_path);
  std::filesystem::rename(hidden, bag_path);
  RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &gated);
  EXPECT_TRUE(restarted.remove_recording(
      {bag_path, pending.front().recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry,
       pending.front().removal_progress.empty() ? pending.front().directory_identity
                                                : pending.front().removal_progress}));
  EXPECT_FALSE(std::filesystem::exists(bag_path));
  EXPECT_TRUE(gated.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagCaptureIntegrationTest, FailedQuarantineLeavesDisplacedRowUnverifiedAndCharged) {
  GatedMetadataStorage gated;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/failed_quarantine_probe");
  capture.on_fault_confirmed("WAITING_STORE");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(1)));
  std::string bag_path;
  {
    std::lock_guard<std::mutex> lock(gated.gate_mutex);
    bag_path = gated.bag_path;
  }
  const auto original = bag_path + ".original";
  std::filesystem::rename(bag_path, original);
  std::filesystem::create_directory(bag_path);
  const auto sentinel = std::filesystem::path(bag_path) / "replacement";
  std::ofstream(sentinel) << "keep";
  gated.fail_quarantine_once.store(true);
  gated.release();
  capture.wait_for_stored_recordings();

  const auto unverified = gated.get_rosbag_file("WAITING_STORE");
  ASSERT_TRUE(unverified.has_value());
  EXPECT_FALSE(unverified->publication_verified);
  EXPECT_FALSE(unverified->directory_identity.empty());
  EXPECT_EQ(gated.get_total_rosbag_storage_bytes(), unverified->size_bytes);
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  capture.stop();

  RosbagRetention retention(gated, {}, test_log_sink(), "test_rosbag_capture");
  retention.set_removal_binding([&](const std::string & path) -> std::optional<std::string> {
    return path == bag_path ? std::optional<std::string>(unverified->directory_identity) : std::nullopt;
  });
  const auto quarantine = retention.quarantine_displaced(bag_path);
  ASSERT_EQ(quarantine.removed_rows, 1u);
  ASSERT_EQ(quarantine.unlink_paths.size(), 1u);
  EXPECT_FALSE(gated.get_rosbag_file("WAITING_STORE").has_value());
  EXPECT_EQ(gated.get_total_rosbag_storage_bytes(), unverified->size_bytes);
  RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &gated);
  EXPECT_FALSE(restarted.remove_recording(quarantine.unlink_paths.front()));
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  const auto pending = gated.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  ASSERT_FALSE(pending.front().directory_identity.empty());
  std::filesystem::remove_all(bag_path);
  std::filesystem::rename(original, bag_path);
  EXPECT_TRUE(restarted.remove_recording(
      {bag_path, pending.front().recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry,
       pending.front().removal_progress.empty() ? pending.front().directory_identity
                                                : pending.front().removal_progress}));
  EXPECT_FALSE(std::filesystem::exists(bag_path));
  EXPECT_TRUE(gated.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagCaptureIntegrationTest, ClosedPostRollRejectsReplacementDirectoryOnBareMount) {
  GatedMetadataStorage gated;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/replacement_volume_probe");
  capture.on_fault_confirmed("FIRST_STORED");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(1)));
  fill_buffer("/replacement_volume_probe");
  capture.on_fault_confirmed("SECOND_REPLACED");
  spin_for(std::chrono::milliseconds(700));
  std::filesystem::path second_path;
  for (const auto & entry : std::filesystem::directory_iterator(temp_dir_)) {
    if (entry.is_directory() && entry.path().filename().string().find("SECOND_REPLACED") != std::string::npos) {
      second_path = entry.path();
      break;
    }
  }
  if (second_path.empty()) {
    gated.release();
    FAIL() << "the second post-roll writer did not create its bag";
  }
  ASSERT_TRUE(std::filesystem::exists(second_path / "metadata.yaml"));
  const auto hidden_root = temp_dir_.string() + ".unmounted";
  std::filesystem::rename(temp_dir_, hidden_root);
  std::filesystem::create_directory(temp_dir_);
  std::filesystem::create_directory(second_path);
  const auto sentinel = second_path / "replacement";
  std::ofstream(sentinel) << "keep";
  gated.release();
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(gated.get_rosbag_file("SECOND_REPLACED").has_value());
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  const auto pending = gated.get_pending_rosbag_removals();
  const auto charged = std::find_if(pending.begin(), pending.end(), [&](const auto & row) {
    return row.file_path == second_path.string();
  });
  EXPECT_NE(charged, pending.end());
  if (charged != pending.end()) {
    EXPECT_GE(charged->size_bytes, 50u * 1024u * 1024u);
  }
  capture.stop();
  std::filesystem::remove_all(temp_dir_);
  std::filesystem::rename(hidden_root, temp_dir_);
  RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &gated);
  ASSERT_TRUE(restarted.recover_unstored(temp_dir_.string()));
  for (const auto & row : gated.get_pending_rosbag_removals()) {
    restarted.remove_recording({row.file_path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry,
                                row.removal_progress});
  }
  EXPECT_FALSE(std::filesystem::exists(second_path));
}

TEST_F(RosbagCaptureIntegrationTest, CapLoserDoesNotUnlinkAReplacementDirectory) {
  GatedMetadataStorage gated;
  const auto future = (temp_dir_ / "future_cap_bag").string();
  std::filesystem::create_directory(future);
  ros2_medkit_fault_manager::RosbagFileInfo old;
  old.fault_code = "CAP_RACE";
  old.file_path = future;
  old.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(future);
  old.size_bytes = 7;
  old.created_at_ns = std::numeric_limits<int64_t>::max();
  RosbagChangeSet seed;
  seed.insert.push_back(old);
  gated.InMemoryFaultStorage::apply_rosbag_changes(seed);

  auto config = create_rosbag_config();
  config.max_bags_per_fault = 1;
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/cap_replacement_probe");
  capture.on_fault_confirmed("CAP_RACE");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(5))) << "the cap loser never reached the store";
  std::string bag_path;
  {
    std::lock_guard<std::mutex> lock(gated.gate_mutex);
    bag_path = gated.bag_path;
  }
  std::filesystem::rename(bag_path, bag_path + ".original");
  std::filesystem::create_directory(bag_path);
  const auto sentinel = std::filesystem::path(bag_path) / "replacement";
  std::ofstream(sentinel) << "keep";

  gated.release();
  capture.wait_for_stored_recordings();
  EXPECT_TRUE(std::filesystem::exists(sentinel)) << "the cap loser removed a replacement directory";
  const auto pending = gated.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().file_path, bag_path);
  EXPECT_NE(pending.front().removal_progress, "");
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FailedStoreDoesNotUnlinkAReplacementDirectory) {
  GatedMetadataStorage gated;
  gated.fail_on_release = true;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/failed_store_replacement_probe");
  capture.on_fault_confirmed("STORE_RACE");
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
  std::filesystem::rename(bag_path, bag_path + ".original");
  std::filesystem::create_directory(bag_path);
  const auto sentinel = std::filesystem::path(bag_path) / "replacement";
  std::ofstream(sentinel) << "keep";

  gated.release();
  capture.wait_for_stored_recordings();
  EXPECT_TRUE(std::filesystem::exists(sentinel)) << "failed metadata cleanup removed a replacement directory";
  EXPECT_FALSE(gated.get_rosbag_file("STORE_RACE").has_value());
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, FailedLiveStoreWithBlockedJournalKeepsPendingAcrossRestart) {
  GatedMetadataStorage gated;
  gated.fail_on_release = true;
  gated.fail_live_only = true;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), &gated, config, create_snapshot_config());
  capture.start();
  fill_buffer("/failed_store_journal_probe");
  capture.on_fault_confirmed("STORE_JOURNAL_DENIED");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!gated.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gated.wait_entered(std::chrono::seconds(5)));
  std::string bag_path;
  {
    std::lock_guard<std::mutex> lock(gated.gate_mutex);
    bag_path = gated.bag_path;
  }
  const auto marker = bag_path + RetentionWorker::kUnstoredJournalSuffix;
  std::filesystem::create_directory(marker);
  gated.release();
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(gated.get_rosbag_file("STORE_JOURNAL_DENIED").has_value());
  const auto pending = gated.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().file_path, bag_path);
  EXPECT_TRUE(pending.front().removal_progress.empty());
  ASSERT_FALSE(pending.front().directory_identity.empty());
  capture.stop();
  std::filesystem::remove(marker);
  RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &gated);
  EXPECT_TRUE(restarted.remove_recording({bag_path, pending.front().recording_id,
                                          ros2_medkit_fault_manager::core::RemovalReason::kRetry,
                                          pending.front().directory_identity}));
  EXPECT_TRUE(gated.get_pending_rosbag_removals().empty());
  EXPECT_FALSE(std::filesystem::exists(bag_path));
}

TEST_F(RosbagCaptureIntegrationTest, NormalCaptureFollowsSymlinkBeforeDotDot) {
  namespace fs = std::filesystem;
  fs::create_directories(temp_dir_ / "actual/child");
  fs::create_directory_symlink(temp_dir_ / "actual/child", temp_dir_ / "link");
  const auto storage_root = temp_dir_ / "link/../bags";
  fs::create_directory(storage_root);
  fs::create_directory(temp_dir_ / "bags");
  std::ofstream(temp_dir_ / "bags/foreign") << "keep";
  auto config = create_rosbag_config();
  config.storage_path = storage_root.string();
  config.duration_after_sec = 0.3;
  RosbagCapture capture(node_.get(), storage_.get(), config, create_snapshot_config());
  capture.start();
  fill_buffer("/symlink_dotdot_probe");
  capture.on_fault_confirmed("LINK_DOTDOT");
  spin_for(std::chrono::milliseconds(900));
  capture.wait_for_stored_recordings();
  const auto row = storage_->get_rosbag_file("LINK_DOTDOT");
  ASSERT_TRUE(row.has_value());
  EXPECT_TRUE(fs::exists(row->file_path));
  EXPECT_TRUE(fs::exists(temp_dir_ / "actual/bags" / fs::path(row->file_path).filename()));
  EXPECT_TRUE(fs::exists(temp_dir_ / "bags/foreign"));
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
  gated.report_fault_event("CLEARED_IN_STORE", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                           "store race", "/node", clock.now().nanoseconds(),
                           ros2_medkit_fault_manager::DebounceConfig{});
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &gated, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/clear_during_store_probe");
  capture.on_fault_confirmed("CLEARED_IN_STORE");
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
  ASSERT_TRUE(gated.clear_fault("CLEARED_IN_STORE"));
  auto cleared = std::async(std::launch::async, [&capture]() {
    capture.on_fault_cleared("CLEARED_IN_STORE");
  });
  EXPECT_EQ(cleared.wait_for(std::chrono::milliseconds(500)), std::future_status::timeout)
      << "the clear's delete ran while the row was still being inserted";

  gated.release();
  cleared.get();
  capture.wait_for_stored_recordings();
  EXPECT_TRUE(gated.get_rosbag_files("CLEARED_IN_STORE").empty()) << "a cleared fault kept its row";
  EXPECT_FALSE(std::filesystem::exists(bag_path)) << "a cleared fault kept its bag";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AClearDuringQuotaEvictionDoesNotBlockTheNextCapture) {
  GatedQuotaVictimStorage storage;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  config.max_total_storage_mb = 0;
  config.auto_cleanup = true;

  RosbagFileInfo victim;
  victim.fault_code = "QUOTA_VICTIM";
  victim.recording_id = "fault_QUOTA_VICTIM_1000";
  victim.file_path = (temp_dir_ / victim.recording_id).string();
  victim.format = "mcap";
  victim.size_bytes = 1;
  victim.created_at_ns = 1000;
  std::filesystem::create_directory(victim.file_path);
  std::ofstream(std::filesystem::path(victim.file_path) / "data") << "victim";
  seed_rosbag_rows(storage, {victim});

  rclcpp::Clock clock;
  storage.report_fault_event("CLEAR_DURING_EVICTION", fd::ReportKind::kFailed,
                             ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "eviction race", "/node",
                             clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});
  RosbagCapture capture(node_.get(), &storage, config, create_snapshot_config());
  capture.start();
  fill_buffer("/clear_during_eviction_probe");
  capture.on_fault_confirmed("CLEAR_DURING_EVICTION");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!storage.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  const bool entered = storage.wait_entered(std::chrono::milliseconds(0));
  if (!entered) {
    storage.release();
    capture.stop();
    FAIL() << "the committed incoming row did not reach quota eviction";
    return;
  }
  const auto incoming = storage.get_rosbag_file("CLEAR_DURING_EVICTION");
  if (!incoming) {
    storage.release();
    capture.stop();
    FAIL() << "the incoming row was not committed before quota eviction";
    return;
  }
  const auto incoming_path = incoming->file_path;
  const bool fault_cleared = storage.clear_fault("CLEAR_DURING_EVICTION");
  capture.on_fault_cleared("CLEAR_DURING_EVICTION");
  const bool cleared = storage.get_rosbag_files("CLEAR_DURING_EVICTION").empty();
  storage.release();
  capture.wait_for_stored_recordings();
  ASSERT_TRUE(fault_cleared);
  ASSERT_TRUE(cleared);
  ASSERT_FALSE(std::filesystem::exists(incoming_path));

  fill_buffer("/after_clear_during_eviction");
  capture.on_fault_confirmed("AFTER_EVICTION_CLEAR");
  EXPECT_TRUE(wait_for_row(storage, "AFTER_EVICTION_CLEAR", std::chrono::milliseconds(8000)))
      << "the completed clear left the next capture blocked by an unconfirmed discard";
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, PublicationRecoveryYieldsWhileQuotaDecisionIsOpen) {
  GatedQuotaVictimStorage storage;
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.3;
  config.max_total_storage_mb = 2;

  RosbagFileInfo victim;
  victim.fault_code = "QUOTA_VICTIM";
  victim.recording_id = "fault_QUOTA_VICTIM_1000";
  victim.file_path = (temp_dir_ / victim.recording_id).string();
  victim.format = "mcap";
  victim.size_bytes = 2 * 1024 * 1024;
  victim.created_at_ns = 1000;
  std::filesystem::create_directory(victim.file_path);
  std::ofstream(std::filesystem::path(victim.file_path) / "data") << "victim";
  seed_rosbag_rows(storage, {victim});

  rclcpp::Clock clock;
  storage.report_fault_event("PUBLICATION_GATE", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                             "publication race", "/node", clock.now().nanoseconds(),
                             ros2_medkit_fault_manager::DebounceConfig{});
  RosbagCapture capture(node_.get(), &storage, config, create_snapshot_config());
  capture.start();
  fill_buffer("/publication_gate_probe");
  capture.on_fault_confirmed("PUBLICATION_GATE");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!storage.wait_entered(std::chrono::milliseconds(0)) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(10));
  }
  if (!storage.wait_entered(std::chrono::milliseconds(0))) {
    storage.release();
    capture.stop();
    FAIL() << "the committed incoming row did not reach quota eviction";
    return;
  }
  const auto incoming = storage.get_rosbag_file("PUBLICATION_GATE");
  if (!incoming) {
    storage.release();
    capture.stop();
    FAIL() << "the incoming row was not committed before quota eviction";
    return;
  }
  EXPECT_FALSE(incoming->publication_verified);
  bool reconciled = false;
  EXPECT_FALSE(capture.with_publication_idle([&]() {
    reconciled = true;
    storage.verify_rosbag_publication(incoming->file_path, incoming->directory_identity);
  }));
  EXPECT_FALSE(reconciled);
  storage.release();
  capture.wait_for_stored_recordings();
  const auto published = storage.get_rosbag_file("PUBLICATION_GATE");
  ASSERT_TRUE(published);
  EXPECT_TRUE(published->publication_verified);
  EXPECT_EQ(storage.publication_verifications.load(), 1);
  EXPECT_TRUE(capture.with_publication_idle([&]() {
    reconciled = true;
    const auto inventory = storage.rosbag_inventory();
    for (const auto & row : inventory.live) {
      if (!row.publication_verified) {
        storage.verify_rosbag_publication(row.file_path, row.directory_identity);
      }
    }
  }));
  EXPECT_TRUE(reconciled);
  EXPECT_EQ(storage.publication_verifications.load(), 1);
  capture.stop();
}

TEST_F(RosbagCaptureTest, RemovalFollowsTheConfiguredParentBeforeDotDot) {
  namespace fs = std::filesystem;
  fs::create_directories(temp_dir_ / "actual/child");
  fs::create_directory_symlink(temp_dir_ / "actual/child", temp_dir_ / "link");
  const auto path = temp_dir_ / "link/../bag";
  fs::create_directory(path);
  std::ofstream(path / "data") << "recording";
  fs::create_directory(temp_dir_ / "bag");
  std::ofstream(temp_dir_ / "bag/keep") << "unrelated";
  InMemoryFaultStorage storage;
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "MOVE";
  row.file_path = path.string() + "/";
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(row.file_path);
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(row.file_path));
  row.directory_identity = *worker.remembered_directory_id(row.file_path);
  seed_rosbag_rows(storage, {row});
  RosbagRetention retention(storage, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  retention.set_removal_binding([&worker](const std::string & candidate) {
    return worker.remembered_directory_id(candidate);
  });
  const auto removal = retention.on_fault_cleared(row.fault_code);
  ASSERT_EQ(removal.unlink_paths.size(), 1u);
  EXPECT_TRUE(worker.remove_recording(removal.unlink_paths.front()));
  EXPECT_FALSE(fs::exists(path));
  EXPECT_TRUE(fs::exists(temp_dir_ / "bag/keep"));
}

TEST_F(RosbagCaptureTest, RemovalKeepsItsDirectoryAcrossStorageFailuresAndMoves) {
  namespace fs = std::filesystem;
  enum class Fault { kBinding, kTraversal, kRmdir, kVolume };
  class Interrupt : public InMemoryFaultStorage {
   public:
    explicit Interrupt(Fault fault) : fault_(fault) {
    }
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      if (!interrupted_ && ((fault_ == Fault::kRmdir) == (id.rfind("empty:", 0) == 0))) {
        interrupted_ = true;
        if (fault_ == Fault::kVolume) {
          InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
          throw std::runtime_error("commit response lost");
        }
        if (fault_ == Fault::kBinding) {
          throw std::runtime_error("database busy");
        }
        if (fs::exists(path)) {
          fs::rename(path, path + ".saved");
        }
        fs::create_directory(path);
        if (fault_ == Fault::kTraversal) {
          std::ofstream(fs::path(path) / "replacement") << "keep";
        }
        if (fault_ == Fault::kRmdir) {
          throw std::runtime_error("empty-phase reply lost after public path reuse");
        }
      }
      InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
    }

   private:
    Fault fault_;
    bool interrupted_{false};
  };
  for (const auto fault : {Fault::kBinding, Fault::kTraversal, Fault::kRmdir, Fault::kVolume}) {
    SCOPED_TRACE(static_cast<int>(fault));
    Interrupt storage(fault);
    const auto volume = temp_dir_ / std::to_string(static_cast<int>(fault));
    const auto path = volume / "bag";
    fs::create_directories(path);
    std::ofstream(path / "data") << "original";
    ros2_medkit_fault_manager::RosbagFileInfo row;
    row.fault_code = "MOVE";
    row.file_path = path.string();
    row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(row.file_path);
    row.size_bytes = 12;
    RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(worker.remember_directory(row.file_path));
    if (fault != Fault::kBinding) {
      row.directory_identity = *worker.remembered_directory_id(row.file_path);
    }
    seed_rosbag_rows(storage, {row});
    RosbagRetention retention(storage, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
    if (fault != Fault::kBinding) {
      retention.set_removal_binding([&worker](const std::string & candidate) {
        return worker.remembered_directory_id(candidate);
      });
    }
    const auto removal = retention.on_fault_cleared(row.fault_code);
    ASSERT_EQ(removal.unlink_paths.size(), 1u);
    auto recording = removal.unlink_paths.front();
    EXPECT_FALSE(worker.remove_recording(recording));
    if (fault == Fault::kBinding) {
      fs::rename(path, volume / "bag.saved");
      fs::create_directory(path);
      std::ofstream(path / "replacement") << "keep";
      // A restart cannot infer the original identity from the new directory.
      recording.reason = ros2_medkit_fault_manager::core::RemovalReason::kRetry;
      RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
      EXPECT_FALSE(restarted.remove_recording(recording));
      worker.retry_removals();
    }
    if (fault == Fault::kVolume) {
      fs::rename(volume, temp_dir_ / "unmounted");
      fs::create_directory(volume);
      const auto pending = storage.get_pending_rosbag_removals();
      ASSERT_EQ(pending.size(), 1u);
      EXPECT_EQ(RetentionWorker::hidden_removals(pending).size(), 1u);
      // A recreated parent with the original recording still visible must cost quota.
      fs::rename(temp_dir_ / "unmounted/bag", path);
      EXPECT_TRUE(RetentionWorker::hidden_removals(pending).empty());
      fs::rename(path, temp_dir_ / "unmounted/bag");
      worker.retry_removals();
      EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
      fs::remove(volume);
      fs::rename(temp_dir_ / "unmounted", volume);
    } else {
      EXPECT_TRUE(fs::is_directory(path));
      if (fault != Fault::kRmdir) {
        EXPECT_TRUE(fs::exists(path / "replacement"));
      } else {
        // The empty-phase reply was lost after isolation. The new public
        // directory survives while retry finishes the old isolated one.
        worker.retry_removals();
        EXPECT_TRUE(fs::is_directory(path));
        EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
        EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 0u);
        continue;
      }
      fs::rename(path, volume / "untouched");
      fs::rename(volume / "bag.saved", path);
    }
    EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
    worker.retry_removals();
    if (fault == Fault::kBinding) {
      // The first attempt never bound this legacy directory. A later name
      // cannot prove it is the original, even after the test restores it.
      EXPECT_TRUE(fs::exists(path));
      EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
    } else {
      EXPECT_FALSE(fs::exists(path));
      EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 0u);
    }
  }
}

TEST_F(RosbagCaptureTest, UnboundPendingRemovalIsNotFinalizedOnAnotherVolume) {
  InMemoryFaultStorage storage;
  const auto parent = temp_dir_ / "replacement_volume";
  std::filesystem::create_directory(parent);
  const auto path = (parent / "hidden_bag").string();
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "HIDDEN_RETRY";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 12;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(row);
  storage.apply_rosbag_changes(changes);

  RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ros2_medkit_fault_manager::core::FreedRecording removal{path, row.recording_id,
                                                          ros2_medkit_fault_manager::core::RemovalReason::kRetry, ""};
  EXPECT_FALSE(restarted.remove_recording(removal));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
}

TEST_F(RosbagCaptureTest, PendingRetryDoesNotConsumeANewBagsDirectoryIdentity) {
  InMemoryFaultStorage storage;
  const auto path = (temp_dir_ / "reused_pending_path").string();
  std::filesystem::create_directory(path);
  ros2_medkit_fault_manager::RosbagFileInfo old;
  old.fault_code = "OLD_PENDING";
  old.file_path = path;
  old.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  old.size_bytes = 12;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(old);
  storage.apply_rosbag_changes(changes);
  storage.set_rosbag_removal_progress(path, "original-directory-identity");
  std::filesystem::remove(path);
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "new") << "keep";

  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path);
  ros2_medkit_fault_manager::core::FreedRecording retry{
      path, old.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry, "original-directory-identity"};
  EXPECT_FALSE(worker.remove_recording(retry));
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().removal_progress, "original-directory-identity");
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "NEW_PENDING")),
            RetentionWorker::UnstoredRemoval::kRemoved)
      << "the old retry consumed the new directory's identity";
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(RosbagCaptureTest, DiscardRetiresTheIdentityBeforePathReuse) {
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  const auto path = (temp_dir_ / "reused_discard_path").string();
  for (int attempt = 0; attempt < 2; ++attempt) {
    std::filesystem::create_directory(path);
    std::ofstream(std::filesystem::path(path) / "data") << attempt;
    worker.remember_directory(path);
    EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "DISCARD")),
              RetentionWorker::UnstoredRemoval::kRemoved);
    EXPECT_FALSE(std::filesystem::exists(path));
  }
}

TEST_F(RosbagCaptureTest, RemovalRetiresAnIdentityRememberedDuringUnlink) {
  class ReentrantProgressStorage : public InMemoryFaultStorage {
   public:
    std::function<void()> during_progress;
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
      if (during_progress) {
        auto callback = std::move(during_progress);
        callback();
      }
    }
  } storage;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  const auto path = (temp_dir_ / "reused_after_removal").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "remove";
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "OLD";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 12;
  ASSERT_TRUE(worker.remember_directory(path));
  row.directory_identity = *worker.remembered_directory_id(path);
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, path});
  changes.bound_removals.emplace(path, row.directory_identity);
  storage.apply_rosbag_changes(changes);
  storage.during_progress = [&]() {
    worker.remember_directory(path);
  };
  ros2_medkit_fault_manager::core::FreedRecording removal{
      path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, row.directory_identity};
  ASSERT_TRUE(worker.remove_recording(removal));
  ASSERT_FALSE(std::filesystem::exists(path));

  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "new") << "remove";
  worker.remember_directory(path);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "NEW_RECORDING")),
            RetentionWorker::UnstoredRemoval::kRemoved)
      << "the removed directory's identity blocked the new recording";
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(RosbagCaptureTest, PendingRemovalRejectsPathSwapAfterIdentitySave) {
  class SwapOnProgress : public InMemoryFaultStorage {
   public:
    std::function<void()> swap;
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
      if (swap) {
        auto action = std::move(swap);
        action();
      }
    }
  } storage;
  const auto path = (temp_dir_ / "pending_swap").string();
  const auto moved = path + ".moved";
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "keep";
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "SWAPPED";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 4;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  row.directory_identity = *worker.remembered_directory_id(path);
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, path});
  changes.bound_removals.emplace(path, row.directory_identity);
  storage.apply_rosbag_changes(changes);
  storage.swap = [&]() {
    std::filesystem::rename(path, moved);
    std::filesystem::create_directory(path);
    std::ofstream(std::filesystem::path(path) / "foreign") << "keep";
  };

  const ros2_medkit_fault_manager::core::FreedRecording removal{
      path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, row.directory_identity};
  EXPECT_FALSE(worker.remove_recording(removal));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "foreign"));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(moved) / "old"));
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_pending_rosbag_removals().front().file_path, path);
}

TEST_F(RosbagCaptureTest, StaleRemovalRetiresOldCachedIdentityForLaterDiscovery) {
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  const auto path = (temp_dir_ / "externally_removed_bag").string();
  std::filesystem::create_directory(path);
  worker.remember_directory(path);
  std::filesystem::remove(path);
  const ros2_medkit_fault_manager::core::FreedRecording stale{
      path, "externally_removed_bag", ros2_medkit_fault_manager::core::RemovalReason::kStale, ""};
  ASSERT_TRUE(worker.remove_recording(stale));

  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "new") << "keep";
  worker.remember_directory(path);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "NEW_STALE")),
            RetentionWorker::UnstoredRemoval::kRemoved)
      << "stale cache entry blocked discovery of the new directory";
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(RosbagCaptureTest, DelayedStaleRemovalPreservesNewCachedIdentity) {
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  const auto path = (temp_dir_ / "reused_stale_path").string();
  std::filesystem::create_directory(path);
  worker.remember_directory(path);
  std::filesystem::remove(path);
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "new") << "keep";
  worker.remember_directory(path, true);

  const ros2_medkit_fault_manager::core::FreedRecording stale{
      path, "reused_stale_path", ros2_medkit_fault_manager::core::RemovalReason::kStale, ""};
  ASSERT_TRUE(worker.remove_recording(stale));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "new"));
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "NEW_STALE")),
            RetentionWorker::UnstoredRemoval::kRemoved)
      << "delayed stale cleanup retired a new capture's identity";
}

TEST_F(RosbagCaptureTest, LostEmptyMarkerReplyNeverRecursesAgain) {
  class LostEmptyReply : public InMemoryFaultStorage {
   public:
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
      if (id.rfind("empty:", 0) == 0 && !lost_) {
        lost_ = true;
        throw std::runtime_error("empty marker commit reply lost");
      }
    }

   private:
    bool lost_{false};
  } storage;
  const auto path = (temp_dir_ / "empty_reply_lost").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "remove";
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "EMPTY_REPLY";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 12;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  row.directory_identity = *worker.remembered_directory_id(path);
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, path});
  changes.bound_removals.emplace(path, row.directory_identity);
  storage.apply_rosbag_changes(changes);
  ros2_medkit_fault_manager::core::FreedRecording removal{
      path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, row.directory_identity};
  EXPECT_FALSE(worker.remove_recording(removal));
  const auto pending_before = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending_before.size(), 1u);
  EXPECT_EQ(pending_before.front().removal_progress.rfind("empty:", 0), 0u);
  EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(path) / "old"));
  const auto sentinel = std::filesystem::path(path) / "new";
  std::filesystem::create_directory(path);
  std::ofstream(sentinel) << "keep";

  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(std::filesystem::file_size(sentinel), 4u);
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagCaptureTest, RejectedEmptyMarkerWriteNeverRecursesAgain) {
  class RejectEmptyWrite : public InMemoryFaultStorage {
   public:
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      if (id.rfind("empty:", 0) == 0 && !rejected_) {
        rejected_ = true;
        throw std::runtime_error("empty marker write rejected");
      }
      InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
    }

   private:
    bool rejected_{false};
  } storage;
  const auto path = (temp_dir_ / "empty_write_rejected").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "remove";
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "EMPTY_REJECTED";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 12;
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  row.directory_identity = *worker.remembered_directory_id(path);
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, path});
  changes.bound_removals.emplace(path, row.directory_identity);
  storage.apply_rosbag_changes(changes);
  ros2_medkit_fault_manager::core::FreedRecording removal{
      path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, row.directory_identity};
  EXPECT_FALSE(worker.remove_recording(removal));
  const auto pending_before = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending_before.size(), 1u);
  EXPECT_NE(pending_before.front().removal_progress.rfind("empty:", 0), 0u);
  EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(path) / "old"));
  const auto sentinel = std::filesystem::path(path) / "new";
  std::filesystem::create_directory(path);
  std::ofstream(sentinel) << "keep";

  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(std::filesystem::file_size(sentinel), 4u);
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagCaptureTest, RejectedEmptyMarkerWriteNeverRecursesAfterRestart) {
  class RejectEmptyWrite : public ros2_medkit_fault_manager::SqliteFaultStorage {
   public:
    RejectEmptyWrite(const std::string & path, ros2_medkit_fault_manager::core::LogSink & sink)
      : SqliteFaultStorage(path, sink) {
    }
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      if (id.rfind("empty:", 0) == 0 && !rejected_) {
        rejected_ = true;
        throw std::runtime_error("empty marker write rejected");
      }
      SqliteFaultStorage::set_rosbag_removal_progress(path, id);
    }

   private:
    bool rejected_{false};
  };
  const auto db = (temp_dir_ / "restart_empty_phase.sqlite").string();
  const auto path = (temp_dir_ / "restart_empty_phase").string();
  std::filesystem::create_directory(path);
  const auto old = std::filesystem::path(path) / "old";
  std::ofstream(old) << "remove";
  RosbagFileInfo row;
  row.fault_code = "RESTART_EMPTY";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 12;
  {
    RejectEmptyWrite storage(db, test_log_sink());
    RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(worker.remember_directory(path));
    const auto identity = worker.remembered_directory_id(path);
    ASSERT_TRUE(identity.has_value());
    row.directory_identity = *identity;
    seed_rosbag_rows(storage, {row});
    RosbagChangeSet changes;
    changes.defer_removal = true;
    changes.remove.push_back({row.fault_code, path});
    changes.bound_removals.emplace(path, *identity);
    storage.apply_rosbag_changes(changes);
    EXPECT_FALSE(worker.remove_recording(
        {path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, *identity}));
    EXPECT_FALSE(std::filesystem::exists(old));
    const auto pending = storage.get_pending_rosbag_removals();
    ASSERT_EQ(pending.size(), 1u);
    EXPECT_EQ(pending.front().removal_progress, *identity);
  }
  const auto sentinel = std::filesystem::path(path) / "new";
  std::filesystem::create_directory(path);
  std::ofstream(sentinel) << "keep";
  {
    ros2_medkit_fault_manager::SqliteFaultStorage storage(db, test_log_sink());
    RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
    const auto pending = storage.get_pending_rosbag_removals();
    ASSERT_EQ(pending.size(), 1u);
    EXPECT_TRUE(restarted.recover_unstored(temp_dir_.string()));
    restarted.post_removals("startup", {{path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry,
                                         pending.front().removal_progress}});
    EXPECT_TRUE(std::filesystem::exists(sentinel)) << "restart recursed into content added after traversal";
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  }
}

TEST_F(RosbagCaptureTest, RecoveryCannotDiscardJournalNeededByQueuedRemoval) {
  class RejectProgress : public ros2_medkit_fault_manager::SqliteFaultStorage {
   public:
    RejectProgress(const std::string & path, ros2_medkit_fault_manager::core::LogSink & sink)
      : SqliteFaultStorage(path, sink) {
    }
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      if (id.rfind("empty:", 0) == 0 && reject_empty_once) {
        reject_empty_once = false;
        throw std::runtime_error("empty-phase write rejected");
      }
      if (id.rfind("empty:", 0) != 0 && id.rfind("missing:", 0) != 0 && reject_bound_once) {
        reject_bound_once = false;
        throw std::runtime_error("first bound-progress write rejected");
      }
      SqliteFaultStorage::set_rosbag_removal_progress(path, id);
    }
    bool reject_bound_once{true};
    bool reject_empty_once{false};
  };
  const auto db = (temp_dir_ / "queued_journal.sqlite").string();
  const auto path = (temp_dir_ / "queued_journal").string();
  std::filesystem::create_directory(path);
  const auto old = std::filesystem::path(path) / "old";
  std::ofstream(old) << "remove";
  RosbagFileInfo row;
  row.fault_code = "QUEUED_JOURNAL";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.size_bytes = 12;
  {
    RejectProgress storage(db, test_log_sink());
    RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(worker.remember_directory(path));
    const auto identity = worker.remembered_directory_id(path);
    ASSERT_TRUE(identity.has_value());
    row.directory_identity = *identity;
    seed_rosbag_rows(storage, {row});
    RosbagChangeSet changes;
    changes.defer_removal = true;
    changes.remove.push_back({row.fault_code, path});
    changes.bound_removals.emplace(path, *identity);
    storage.apply_rosbag_changes(changes);
    EXPECT_FALSE(worker.remove_recording(
        {path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, *identity}));
    EXPECT_TRUE(std::filesystem::exists(old));
    EXPECT_TRUE(worker.recover_unstored(temp_dir_.string()));
    storage.reject_empty_once = true;
    worker.retry_removals();
    EXPECT_FALSE(std::filesystem::exists(old));
    ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  }
  const auto sentinel = std::filesystem::path(path) / "new";
  std::filesystem::create_directory(path);
  std::ofstream(sentinel) << "keep";
  {
    ros2_medkit_fault_manager::SqliteFaultStorage storage(db, test_log_sink());
    RetentionWorker restarted(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
    const auto pending = storage.get_pending_rosbag_removals();
    ASSERT_EQ(pending.size(), 1u);
    EXPECT_TRUE(restarted.recover_unstored(temp_dir_.string()));
    restarted.post_removals("startup", {{path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry,
                                         pending.front().removal_progress}});
    EXPECT_TRUE(std::filesystem::exists(sentinel)) << "restart removed a new child after recovery lost its journal";
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  }
}

TEST_F(RosbagCaptureTest, BoundRetryWithoutTraversalJournalCannotRecurse) {
  InMemoryFaultStorage storage;
  const auto path = (temp_dir_ / "legacy_bound_retry").string();
  std::filesystem::create_directory(path);
  const auto sentinel = std::filesystem::path(path) / "new";
  std::ofstream(sentinel) << "keep";
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  const auto identity = worker.remembered_directory_id(path);
  ASSERT_TRUE(identity.has_value());
  RosbagFileInfo row;
  row.fault_code = "LEGACY_BOUND_RETRY";
  row.file_path = path;
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(path);
  row.directory_identity = *identity;
  row.size_bytes = 12;
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, path});
  changes.bound_removals.emplace(path, *identity);
  storage.apply_rosbag_changes(changes);
  storage.set_rosbag_removal_progress(path, *identity);
  ASSERT_FALSE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));

  EXPECT_FALSE(worker.remove_recording(
      {path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kRetry, *identity}));
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
}

TEST_F(RosbagCaptureTest, UnboundRemovalDoesNotAdoptAReplacementAfterParentReturns) {
  InMemoryFaultStorage storage;
  const auto parent = temp_dir_ / "legacy_parent";
  const auto original_parent = temp_dir_ / "original_parent";
  const auto path = parent / "bag";
  std::filesystem::create_directory(parent);
  std::filesystem::create_directory(path);
  std::ofstream(path / "original") << "keep";
  RosbagFileInfo row;
  row.fault_code = "LEGACY_UNBOUND";
  row.file_path = path.string();
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(row.file_path);
  row.size_bytes = 12;
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, row.file_path});
  storage.apply_rosbag_changes(changes);

  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  std::filesystem::rename(parent, original_parent);
  EXPECT_FALSE(worker.remove_recording(
      {row.file_path, row.recording_id, ros2_medkit_fault_manager::core::RemovalReason::kCleared, ""}));
  std::filesystem::create_directory(parent);
  std::filesystem::create_directory(path);
  const auto sentinel = path / "replacement";
  std::ofstream(sentinel) << "keep";
  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_TRUE(std::filesystem::exists(original_parent / "bag" / "original"));
}

TEST_F(RosbagCaptureTest, LostMissingMarkerReplyNeverRecursesIntoRestoredDirectory) {
  class LostMissingReply : public InMemoryFaultStorage {
   public:
    void set_rosbag_removal_progress(const std::string & path, const std::string & id) override {
      InMemoryFaultStorage::set_rosbag_removal_progress(path, id);
      if (id.rfind("missing:", 0) == 0 && !lost_) {
        lost_ = true;
        throw std::runtime_error("missing marker commit reply lost");
      }
    }

   private:
    bool lost_{false};
  } storage;
  const auto path = temp_dir_ / "missing_reply_lost";
  const auto saved = temp_dir_ / "missing_reply_saved";
  std::filesystem::create_directory(path);
  std::ofstream(path / "old") << "keep";
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "MISSING_REPLY";
  row.file_path = path.string();
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(row.file_path);
  row.size_bytes = 12;
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, row.file_path});
  storage.apply_rosbag_changes(changes);

  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  std::filesystem::rename(path, saved);
  ros2_medkit_fault_manager::core::FreedRecording removal{row.file_path, row.recording_id,
                                                          ros2_medkit_fault_manager::core::RemovalReason::kCleared, ""};
  EXPECT_FALSE(worker.remove_recording(removal));
  std::filesystem::rename(saved, path);
  const auto sentinel = path / "new";
  std::ofstream(sentinel) << "keep";

  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
}

TEST_F(RosbagCaptureTest, BoundMissingRecordingRetainsChargeUntilItsDirectoryReturns) {
  InMemoryFaultStorage storage;
  const auto path = temp_dir_ / "bound_missing";
  const auto saved = temp_dir_ / "bound_missing_saved";
  std::filesystem::create_directory(path);
  std::ofstream(path / "old") << "keep";
  RetentionWorker worker(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path.string()));
  auto row = unstored_row(path.string(), "BOUND_MISSING");
  row.size_bytes = 12;
  row.directory_identity = *worker.remembered_directory_id(row.file_path);
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, row.file_path});
  storage.apply_rosbag_changes(changes);

  std::filesystem::rename(path, saved);
  ros2_medkit_fault_manager::core::FreedRecording removal{row.file_path, row.recording_id,
                                                          ros2_medkit_fault_manager::core::RemovalReason::kCleared,
                                                          row.directory_identity};
  worker.remove_recording(removal);
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u)
      << "an absent bound name cannot prove the original bytes were freed";
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
  std::filesystem::rename(saved, path);
  worker.retry_removals();
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagCaptureTest, FinalizationRetryNeverUnlinksTheSamePathAgain) {
  class FailOnce : public InMemoryFaultStorage {
   public:
    void finish_rosbag_removal(const std::string & path, const std::string & expected_progress) override {
      InMemoryFaultStorage::finish_rosbag_removal(path, expected_progress);
      if (first_) {
        first_ = false;
        throw std::runtime_error("finalization commit reply lost");
      }
    }

   private:
    bool first_{true};
  } storage;

  const auto path = temp_dir_ / "retry";
  std::filesystem::create_directory(path);
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "test_rosbag_capture",
                                                  RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker->remember_directory(path.string()));
  ros2_medkit_fault_manager::RosbagFileInfo row;
  row.fault_code = "RETRY";
  row.file_path = path.string();
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(row.file_path);
  row.directory_identity = *worker->remembered_directory_id(row.file_path);
  row.size_bytes = 12;
  seed_rosbag_rows(storage, {row});
  auto retention =
      std::make_shared<RosbagRetention>(storage, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  RosbagCapture capture(node_.get(), &storage, create_rosbag_config(), create_snapshot_config(), retention, worker);
  const auto removal = retention->on_fault_cleared(row.fault_code);
  ASSERT_EQ(removal.unlink_paths.size(), 1u);
  EXPECT_TRUE(worker->remove_recording(removal.unlink_paths.front()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 0u);
  const auto quarantine = temp_dir_ / (".ros2_medkit_removing_" + std::to_string(::geteuid()));
  for (const auto & entry : std::filesystem::directory_iterator(quarantine)) {
    EXPECT_NE(entry.path().extension(), ".intent") << "committed finalization left a terminal intent";
  }

  std::filesystem::create_directory(path);
  std::ofstream(path / "new") << "keep";
  ASSERT_TRUE(worker->remember_directory(path.string(), true));
  auto newer = row;
  newer.fault_code = "NEW_RETRY";
  newer.directory_identity = *worker->remembered_directory_id(newer.file_path);
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(newer);
  storage.apply_rosbag_changes(changes);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
  worker->retry_removals();
  EXPECT_TRUE(std::filesystem::exists(path / "new"));
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_pending_rosbag_removals().front().fault_code, "NEW_RETRY");
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 12u);
}

TEST_F(RosbagCaptureIntegrationTest, ClearLeavesTheUnlinkToTheWorker) {
  // The clear runs on the executor. Its rows become pending inside the call. The
  // directory, which can be large, goes on the retention worker.
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_after_sec = 0.0;  // stored inside on_fault_confirmed()
  auto snapshot_config = create_snapshot_config();
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "test_rosbag_capture",
                                                  RetentionWorker::Mode::kThread, storage_.get());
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
  capture.on_fault_confirmed("CLEARED_ON_WORKER");
  const auto row = storage_->get_rosbag_file("CLEARED_ON_WORKER");
  ASSERT_TRUE(row.has_value()) << "fill_buffer() buffered nothing, so no recording was stored";

  capture.on_fault_cleared("CLEARED_ON_WORKER");
  EXPECT_FALSE(storage_->get_rosbag_file("CLEARED_ON_WORKER").has_value()) << "the clear left its row";
  EXPECT_TRUE(std::filesystem::exists(row->file_path)) << "the clear removed the directory on its own thread";

  const auto pending_before_worker = storage_->get_pending_rosbag_removals();
  EXPECT_EQ(pending_before_worker.size(), 1u);
  if (pending_before_worker.size() == 1u) {
    EXPECT_FALSE(pending_before_worker.front().directory_identity.empty())
        << "a restart before the worker starts would leave an unbound pending recording";
  }
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), row->size_bytes);
  unblock.set_value();
  std::promise<void> barrier;
  auto reached = barrier.get_future();
  worker->post("barrier", [&barrier]() {
    barrier.set_value();
  });
  ASSERT_EQ(reached.wait_for(std::chrono::seconds(10)), std::future_status::ready) << "the worker is stuck";
  EXPECT_FALSE(std::filesystem::exists(row->file_path)) << "the worker did not remove the directory";
  EXPECT_TRUE(storage_->get_pending_rosbag_removals().empty());
  EXPECT_EQ(storage_->get_total_rosbag_storage_bytes(), 0u);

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

  capture.on_fault_confirmed("ROOT_CAUSE");
  capture.on_fault_confirmed("CORRELATED");

  // Let the post-fault timer fire and finalise the recording.
  spin_for(std::chrono::milliseconds(1600));
  capture.wait_for_stored_recordings();

  auto root = storage_->get_rosbag_file("ROOT_CAUSE");
  ASSERT_TRUE(root.has_value()) << "the first fault must produce a bag";
  auto correlated = storage_->get_rosbag_file("CORRELATED");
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

  capture.on_fault_confirmed("ROOT_CAUSE");
  capture.on_fault_confirmed("CORRELATED");
  spin_for(std::chrono::milliseconds(1600));
  capture.wait_for_stored_recordings();

  auto root = storage_->get_rosbag_file("ROOT_CAUSE");
  ASSERT_TRUE(root.has_value());
  ASSERT_TRUE(storage_->get_rosbag_file("CORRELATED").has_value());
  const std::string bag_path = root->file_path;

  // Auto-cleanup of one fault must not pull the bag out from under its sibling.
  capture.on_fault_cleared("CORRELATED");
  EXPECT_TRUE(std::filesystem::exists(bag_path));
  EXPECT_TRUE(storage_->get_rosbag_file("ROOT_CAUSE").has_value());

  // The last reference going away does delete it.
  capture.on_fault_cleared("ROOT_CAUSE");
  EXPECT_FALSE(std::filesystem::exists(bag_path));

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

  capture.on_fault_confirmed("ROOT_CAUSE");
  capture.on_fault_confirmed("CORRELATED");
  // The attached fault clears before the post-roll timer fires. Its row has not
  // been written yet - it must be forgotten, not resurrected at finalize, where
  // a leftover row would pin the shared bag forever.
  capture.on_fault_cleared("CORRELATED");

  ASSERT_TRUE(wait_for_row("ROOT_CAUSE", std::chrono::milliseconds(8000)));
  EXPECT_FALSE(storage_->get_rosbag_file("CORRELATED").has_value())
      << "a fault cleared during the post-roll must not get a row at finalize";

  // With no leftover row the bag belongs to the primary alone: clearing it
  // must unlink the recording.
  auto root = storage_->get_rosbag_file("ROOT_CAUSE");
  ASSERT_TRUE(root.has_value());
  capture.on_fault_cleared("ROOT_CAUSE");
  EXPECT_FALSE(storage_->get_rosbag_file("ROOT_CAUSE").has_value());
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
  capture.on_fault_confirmed("UNREADABLE");

  // The post-roll timer runs inside spin_some, so a throw from the finalize ends the test here.
  ASSERT_TRUE(wait_for_row("UNREADABLE", std::chrono::milliseconds(8000)));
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
  row.file_path = bag_dir.string();
  row.format = "mcap";
  row.size_bytes = 1;
  row.created_at_ns = 1000;
  seed_rosbag_rows(storage, {row});
  auto rosbag_config = create_rosbag_config();
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &storage, rosbag_config, snapshot_config);

  EXPECT_NO_THROW(capture.on_fault_cleared("UNREACHABLE"));
  EXPECT_EQ(storage.delete_attempts, 1u) << "the cleanup never reached the store";
  EXPECT_TRUE(storage.get_rosbag_file("UNREACHABLE").has_value()) << "the failed removal took the row";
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

  capture.on_fault_confirmed("ROOT_CAUSE");
  capture.on_fault_confirmed("CORRELATED");
  // The fault that opened the recording clears mid post-roll; the attached
  // sibling still needs the bag, so the recording finalises for it alone.
  capture.on_fault_cleared("ROOT_CAUSE");

  ASSERT_TRUE(wait_for_row("CORRELATED", std::chrono::milliseconds(8000)));
  EXPECT_FALSE(storage_->get_rosbag_file("ROOT_CAUSE").has_value())
      << "the cleared primary must not get a row at finalize";

  auto correlated = storage_->get_rosbag_file("CORRELATED");
  ASSERT_TRUE(correlated.has_value());
  EXPECT_TRUE(std::filesystem::exists(correlated->file_path));

  capture.on_fault_cleared("CORRELATED");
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

  capture.on_fault_confirmed("ROOT_CAUSE");
  capture.on_fault_confirmed("CORRELATED");
  capture.on_fault_cleared("CORRELATED");
  capture.on_fault_cleared("ROOT_CAUSE");

  // Let the post-roll timer fire with nothing left to register.
  spin_for(std::chrono::milliseconds(1500));
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage_->get_rosbag_file("ROOT_CAUSE").has_value());
  EXPECT_FALSE(storage_->get_rosbag_file("CORRELATED").has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "a bag nobody references must not be left on disk";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, DetachedBagDistinguishesPendingRollbackFromUnknownCommit) {
  for (const bool uncertain : {false, true}) {
    SCOPED_TRACE(uncertain ? "in doubt" : "rolled back");
    const auto initial_bags = count_bag_dirs();
    PendingStageOutcomeStorage storage(uncertain);
    const std::string code = uncertain ? "UNCERTAIN_STAGE" : "ROLLED_BACK_STAGE";
    rclcpp::Clock clock;
    storage.report_fault_event(code, fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "stage outcome", "/node", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});
    auto config = create_rosbag_config();
    config.duration_after_sec = 0.3;
    RosbagCapture capture(node_.get(), &storage, config, create_snapshot_config());
    capture.start();
    fill_buffer("/pending_stage_outcome_probe");
    capture.on_fault_confirmed(code);
    ASSERT_TRUE(storage.clear_fault(code));
    capture.on_fault_cleared(code);
    spin_for(std::chrono::milliseconds(1200));
    capture.wait_for_stored_recordings();
    EXPECT_EQ(storage.stage_attempts, 1u);
    EXPECT_FALSE(storage.get_rosbag_file(code).has_value());
    if (uncertain) {
      EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
      EXPECT_EQ(count_bag_dirs(), initial_bags + 1) << "an uncertain commit must keep the original bag";
    } else {
      EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
      EXPECT_EQ(count_bag_dirs(), initial_bags) << "a definite rollback left an unreachable bag";
    }
    capture.stop();
  }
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
    capture.on_fault_confirmed(code);
  }

  ASSERT_TRUE(wait_for_row(codes[0], std::chrono::milliseconds(10000)));

  auto primary = storage_->get_rosbag_file(codes[0]);
  ASSERT_TRUE(primary.has_value());
  for (size_t i = 1; i < 33; ++i) {
    auto row = storage_->get_rosbag_file(codes[i]);
    ASSERT_TRUE(row.has_value()) << codes[i] << " is within the cap and must resolve to the recording";
    EXPECT_EQ(row->file_path, primary->file_path);
  }
  EXPECT_FALSE(storage_->get_rosbag_file(codes[33]).has_value())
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
  storage_->report_fault_event("FAULT_A", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "fault a", "/scope_source_a", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event("FAULT_B", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "fault b", "/scope_source_b", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});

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

  capture.on_fault_confirmed("FAULT_A");
  capture.on_fault_confirmed("FAULT_B");  // lands inside A's post-roll, attaches

  // Keep both topics flowing during the post-roll so the widened filter has
  // B's data to write.
  for (int i = 0; i < 20; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row("FAULT_B", std::chrono::milliseconds(12000)));

  auto row_a = storage_->get_rosbag_file("FAULT_A");
  auto row_b = storage_->get_rosbag_file("FAULT_B");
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

  capture.on_fault_confirmed("BEFORE_STOP");
  capture.stop();

  auto before = storage_->get_rosbag_file("BEFORE_STOP");
  ASSERT_TRUE(before.has_value()) << "a post-roll cut short by stop() must still leave a usable bag";

  // Restart and confirm again: the new fault must get its own recording.
  capture.start();
  fill_buffer("/rosbag_stop_probe_2");

  capture.on_fault_confirmed("AFTER_RESTART");
  capture.stop();

  auto after = storage_->get_rosbag_file("AFTER_RESTART");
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

  capture.on_fault_confirmed("BOUNDARY_A");
  ASSERT_TRUE(wait_for_row("BOUNDARY_A", std::chrono::milliseconds(8000)));

  // A's flush drained the deque, its post-roll diverted direct writes, and no
  // publisher exists any more: the buffer is empty. Confirming now used to be
  // a warn-and-return no-op that left the fault with no recording at all.
  capture.on_fault_confirmed("BOUNDARY_B");

  ASSERT_TRUE(wait_for_row("BOUNDARY_B", std::chrono::milliseconds(8000)))
      << "a fault confirmed right after the previous post-roll finalised must get a post-fault-only bag";
  auto row_a = storage_->get_rosbag_file("BOUNDARY_A");
  auto row_b = storage_->get_rosbag_file("BOUNDARY_B");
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

  capture.on_fault_confirmed("BOUNDARY_A");
  ASSERT_TRUE(wait_for_row("BOUNDARY_A", std::chrono::milliseconds(8000)));

  capture.on_fault_confirmed("BOUNDARY_B");  // empty buffer -> post-fault-only recording
  capture.on_fault_confirmed("BOUNDARY_C");  // lands inside B's post-roll -> attaches

  ASSERT_TRUE(wait_for_row("BOUNDARY_B", std::chrono::milliseconds(8000)));
  auto row_b = storage_->get_rosbag_file("BOUNDARY_B");
  auto row_c = storage_->get_rosbag_file("BOUNDARY_C");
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
  capture.on_fault_confirmed("NO_WINDOW");
  spin_for(std::chrono::milliseconds(300));

  EXPECT_FALSE(storage_->get_rosbag_file("NO_WINDOW").has_value());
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

  capture.on_fault_confirmed("SHORT_CONTENT");
  ASSERT_TRUE(wait_for_row("SHORT_CONTENT", std::chrono::milliseconds(8000)));

  auto row = storage_->get_rosbag_file("SHORT_CONTENT");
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

  capture.on_fault_confirmed("IMMEDIATE_CONTENT");

  auto row = storage_->get_rosbag_file("IMMEDIATE_CONTENT");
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
  capture.on_fault_confirmed("IO_FAIL_EMPTY");
  // Wait past duration_after_sec: a wrongly-opened post-roll would finalise
  // and store a row for the fault.
  spin_for(std::chrono::milliseconds(900));
  EXPECT_FALSE(storage_->get_rosbag_file("IO_FAIL_EMPTY").has_value());

  // Buffered flush hits the I/O error.
  fill_buffer("/rosbag_io_error_probe");
  capture.on_fault_confirmed("IO_FAIL_FULL");
  spin_for(std::chrono::milliseconds(900));
  EXPECT_FALSE(storage_->get_rosbag_file("IO_FAIL_FULL").has_value());

  // Repair the path (now a directory) - later faults must capture normally.
  std::filesystem::remove(blocked);
  std::filesystem::create_directories(blocked);
  fill_buffer("/rosbag_io_error_probe_2");
  capture.on_fault_confirmed("IO_RECOVERED");
  ASSERT_TRUE(wait_for_row("IO_RECOVERED", std::chrono::milliseconds(8000)))
      << "an earlier I/O failure must not corrupt the state machine for a fault with a working path";
  EXPECT_TRUE(std::filesystem::exists(storage_->get_rosbag_file("IO_RECOVERED")->file_path));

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
    auto snapshot_config = create_snapshot_config();
    RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);

    capture.start();
    // No publisher at all: the buffer is empty and the post-roll records nothing.
    const std::string fault_code = "ZERO_MSG_" + format;
    capture.on_fault_confirmed(fault_code);

    ASSERT_TRUE(wait_for_row(fault_code, std::chrono::milliseconds(8000)))
        << "zero-message post-fault-only bag did not finalise on " << format;
    auto row = storage_->get_rosbag_file(fault_code);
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
    EXPECT_EQ(bag_message_count(row->file_path), 0) << "this bag is supposed to be the empty one on " << format;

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

  capture.on_fault_confirmed("CONTENT_A");
  ASSERT_TRUE(wait_for_row("CONTENT_A", std::chrono::milliseconds(10000)));

  capture.on_fault_confirmed("CONTENT_B");
  // on_fault_confirmed armed B's window before returning, so everything published
  // from here lands inside it and has to reach B's bag.
  publish_for(pub, std::chrono::milliseconds(1000));

  ASSERT_TRUE(wait_for_row("CONTENT_B", std::chrono::milliseconds(10000)));
  auto row_b = storage_->get_rosbag_file("CONTENT_B");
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
  storage_->report_fault_event("SCOPED_A", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "scoped a", "/boundary_scope_source_a", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event("SCOPED_B", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "scoped b", "/boundary_scope_source_b", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 40; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed("SCOPED_A");
  ASSERT_TRUE(wait_for_row("SCOPED_A", std::chrono::milliseconds(12000)));

  // Nothing was published since A's flush drained the buffer: B is the boundary.
  capture.on_fault_confirmed("SCOPED_B");
  for (int i = 0; i < 20; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row("SCOPED_B", std::chrono::milliseconds(12000)));
  auto row_b = storage_->get_rosbag_file("SCOPED_B");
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
  storage_->report_fault_event("SCOPE_RACE_A", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "scope race a", "/scope_race_source_a", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event("SCOPE_RACE_B", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "scope race b", "/scope_race_source_b", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 40; ++i) {
    pub_a->publish(msg);
    pub_b->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed("SCOPE_RACE_A");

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
      capture.on_fault_confirmed("SCOPE_RACE_B");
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
  auto row_b = storage_->get_rosbag_file("SCOPE_RACE_B");
  while (!own_bag(row_b) && std::chrono::steady_clock::now() < deadline) {
    spin_for(std::chrono::milliseconds(100));
    row_b = storage_->get_rosbag_file("SCOPE_RACE_B");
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
  capture.on_fault_confirmed("RACE_A");

  // Hammer the boundary for the whole of A's window: every call while A records
  // attaches and returns, and the first one after the guard drops takes the
  // boundary path - the instant A's finalise is still in flight.
  std::atomic<bool> stop_racer{false};
  std::thread racer([&capture, &stop_racer]() {
    while (!stop_racer.load()) {
      capture.on_fault_confirmed("RACE_B");
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });

  publish_for(pub, std::chrono::milliseconds(1200));
  stop_racer.store(true);
  racer.join();
  publish_for(pub, std::chrono::milliseconds(600));

  ASSERT_TRUE(wait_for_row("RACE_B", std::chrono::milliseconds(12000)));
  auto row_b = storage_->get_rosbag_file("RACE_B");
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
    capture.on_fault_confirmed(code);
  }

  ASSERT_TRUE(wait_for_row(codes[0], std::chrono::milliseconds(12000)));
  auto primary = storage_->get_rosbag_file(codes[0]);
  ASSERT_TRUE(primary.has_value());
  for (size_t i = 1; i < 33; ++i) {
    auto row = storage_->get_rosbag_file(codes[i]);
    ASSERT_TRUE(row.has_value()) << codes[i] << " is within the cap and must resolve to the recording";
    EXPECT_EQ(row->file_path, primary->file_path);
  }
  EXPECT_FALSE(storage_->get_rosbag_file(codes[33]).has_value())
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
  capture.on_fault_confirmed("CLEARED_BOUNDARY");  // empty buffer -> post-fault-only
  spin_for(std::chrono::milliseconds(200));
  capture.on_fault_cleared("CLEARED_BOUNDARY");
  spin_for(std::chrono::milliseconds(2000));  // past the window, finalise ran
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage_->get_rosbag_file("CLEARED_BOUNDARY").has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "the bag of a fault cleared inside its own window must be discarded";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, MetadataStoreFailureDiscardsTheBagInsteadOfOrphaningIt) {
  // If the row cannot be written, nothing can ever reach the bag: retrieval is
  // keyed by fault code and quota accounting enumerates rows, so a kept directory
  // would occupy disk that nothing can find and nothing can evict.
  RosbagMetadataFailingStorage failing_storage;
  auto rosbag_config = create_rosbag_config();
  rosbag_config.duration_sec = 2.0;
  rosbag_config.duration_after_sec = 0.3;
  auto snapshot_config = create_snapshot_config();
  RosbagCapture capture(node_.get(), &failing_storage, rosbag_config, snapshot_config);

  capture.start();
  capture.on_fault_confirmed("STORE_FAILS");  // empty buffer -> post-fault-only
  spin_for(std::chrono::milliseconds(1200));  // past the window, finalise ran
  capture.wait_for_stored_recordings();

  ASSERT_GT(failing_storage.store_attempts, 0u)
      << "the recording never reached the metadata store, so no row and no directory prove nothing";
  EXPECT_FALSE(failing_storage.get_rosbag_file("STORE_FAILS").has_value());
  EXPECT_EQ(count_bag_dirs(), 0u) << "a bag that no row can reference must not be left on disk";

  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, StoreTimeQuotaWaitsForAnUnchargedEarlierJournal) {
  PendingStageOutcomeStorage storage(false);
  auto config = create_rosbag_config();
  config.duration_after_sec = 0.4;
  config.max_total_storage_mb = 1;
  RosbagCapture capture(node_.get(), &storage, config, create_snapshot_config());
  capture.start();
  capture.on_fault_confirmed("QUEUED_B");  // B is admitted before A publishes its journal.

  const auto a_path = (temp_dir_ / "unstored_A").string();
  std::filesystem::create_directory(a_path);
  std::ofstream(std::filesystem::path(a_path) / "remaining.mcap") << "unaccounted bytes";
  ros2_medkit_fault_manager::RosbagFileInfo a;
  a.fault_code = "UNSTORED_A";
  a.recording_id = "unstored_A";
  a.file_path = a_path;
  a.format = "mcap";
  a.size_bytes = 1024 * 1024;
  RetentionWorker first(test_log_sink(), "test_rosbag_capture", RetentionWorker::Mode::kInline, &storage);
  first.remember_directory(a_path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, a));

  spin_for(std::chrono::milliseconds(1000));
  capture.wait_for_stored_recordings();
  EXPECT_GE(storage.stage_attempts, 2u) << "the journal scan and B's discard were not exercised";
  EXPECT_FALSE(storage.get_rosbag_file("QUEUED_B")) << "B must not be stored while A's journal cannot be charged";
  EXPECT_TRUE(std::filesystem::exists(a_path + RetentionWorker::kUnstoredJournalSuffix));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(a_path) / "remaining.mcap"));
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, AFailingQuotaSweepKeepsTheBagItJustStored) {
  // The mirror image of the test above, and the case its double cannot reach. The
  // sweep runs AFTER the insert has committed, so a failure there says
  // nothing about this recording. Discarding the bag then strands the rows just
  // written: unreadable for good, because retrieval is keyed by fault code, and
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
  older.file_path = (temp_dir_ / "fault_OLDER_1000").string();
  older.format = "mcap";
  older.size_bytes = 1;
  older.created_at_ns = 1000;
  seed_rosbag_rows(sweep_failing_storage, {older});
  RosbagCapture capture(node_.get(), &sweep_failing_storage, rosbag_config, snapshot_config);

  capture.start();
  fill_buffer("/sweep_failure_probe");
  capture.on_fault_confirmed("SWEEP_FAILS");
  EXPECT_TRUE(wait_for_row(sweep_failing_storage, "SWEEP_FAILS", std::chrono::milliseconds(8000)));
  // The sweep runs in the same store as the insert, which this waits out.
  capture.wait_for_stored_recordings();

  auto row = sweep_failing_storage.get_rosbag_file("SWEEP_FAILS");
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
  // because retrieval is keyed by fault code, and uncounted, because the quota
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
  EXPECT_NO_THROW(capture.on_fault_confirmed("IMMEDIATE_STORE_FAILS"));
  spin_for(std::chrono::milliseconds(200));

  ASSERT_GT(failing_storage.store_attempts, 0u)
      << "fill_buffer() buffered nothing, so the confirmation returned before opening a bag and the "
         "assertions below hold for the wrong reason";
  EXPECT_FALSE(failing_storage.get_rosbag_file("IMMEDIATE_STORE_FAILS").has_value());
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
    capture.on_fault_confirmed("QUOTA_ROOMY");
    ASSERT_TRUE(wait_for_row("QUOTA_ROOMY", std::chrono::milliseconds(8000)));
    auto row = storage_->get_rosbag_file("QUOTA_ROOMY");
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
    capture.on_fault_confirmed("QUOTA_TIGHT");
    ASSERT_TRUE(wait_for_row("QUOTA_TIGHT", std::chrono::milliseconds(8000)))
        << "a recording larger than the quota was deleted by its own sweep";
    // The sweep runs on the store worker right after the row is stored.
    capture.wait_for_stored_recordings();
    EXPECT_TRUE(std::filesystem::exists(storage_->get_rosbag_file("QUOTA_TIGHT")->file_path));

    EXPECT_FALSE(storage_->get_rosbag_file("QUOTA_ROOMY").has_value())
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
  capture.on_fault_confirmed("MANIFEST_IMMEDIATE");

  auto row = storage_->get_rosbag_file("MANIFEST_IMMEDIATE");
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

  capture.on_fault_confirmed("PATH_COLLISION");

  auto row = storage_->get_rosbag_file("PATH_COLLISION");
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
  capture.on_fault_confirmed("SPLIT_BOUNDARY");  // empty buffer -> post-fault-only

  auto pub = node_->create_publisher<std_msgs::msg::String>("/split_probe", 10);
  std_msgs::msg::String msg;
  msg.data = std::string(200 * 1024, 'x');
  for (int i = 0; i < 30; ++i) {
    pub->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row("SPLIT_BOUNDARY", std::chrono::milliseconds(12000)));
  auto row = storage_->get_rosbag_file("SPLIT_BOUNDARY");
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
  storage_->report_fault_event("WIDEN_C", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "widen c", "/widen_source_c", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});
  storage_->report_fault_event("WIDEN_D", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "widen d", "/widen_source_d", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});
  // The fault that opens the boundary recording needs a reported source too, or its
  // scope resolves to nothing and the recording degrades to writing every topic -
  // which is what the bystander assertion below catches.
  storage_->report_fault_event("WIDEN_C2", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "widen c2", "/widen_source_c", clock.now().nanoseconds(),
                               ros2_medkit_fault_manager::DebounceConfig{});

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

  capture.on_fault_confirmed("WIDEN_C");
  ASSERT_TRUE(wait_for_row("WIDEN_C", std::chrono::milliseconds(12000)));

  // Buffer drained by C's flush: this one is the boundary, scoped to C alone.
  capture.on_fault_confirmed("WIDEN_C2");
  spin_for(std::chrono::milliseconds(300));
  // D confirms inside that window and attaches, so its topics join from here on.
  capture.on_fault_confirmed("WIDEN_D");
  for (int i = 0; i < 30; ++i) {
    pub_c->publish(msg);
    pub_d->publish(msg);
    pub_bystander->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row("WIDEN_D", std::chrono::milliseconds(12000)));
  auto row_d = storage_->get_rosbag_file("WIDEN_D");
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
  capture.on_fault_prefailed("CLEARED_EARLY");
  spin_for(std::chrono::milliseconds(50));
  capture.on_fault_cleared("CLEARED_EARLY");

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
  capture.on_fault_confirmed("DIRECT_CONFIRM");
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
    EXPECT_LE(name.size() + std::string(RetentionWorker::kUnstoredJournalSuffix).size(), kNameMax)
        << "recovery journal exceeds NAME_MAX at fault_code length " << length;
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
  storage_->report_fault_event("CLEARED_WHILE_OPENING", fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "cleared while opening", "/test_source",
                               clock.now().nanoseconds(), ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();
  capture.on_fault_confirmed("CLEARED_WHILE_OPENING");
  storage_->clear_fault("CLEARED_WHILE_OPENING");
  spin_for(std::chrono::milliseconds(1500));
  capture.wait_for_stored_recordings();

  EXPECT_FALSE(storage_->get_rosbag_file("CLEARED_WHILE_OPENING").has_value())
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
  storage_->report_fault_event("CAP_PRIMARY", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "cap primary", "/cap_primary_source", clock.now().nanoseconds(), debounce);
  storage_->report_fault_event("CAP_LATE", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                               "cap late", "/cap_late_source", clock.now().nanoseconds(), debounce);

  RosbagCapture capture(node_.get(), storage_.get(), rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 20; ++i) {
    pub_primary->publish(msg);
    pub_late->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed("CAP_PRIMARY");
  // Fill the attachment set past its cap, then confirm the one whose topics matter.
  // The fillers report the PRIMARY node as their source on purpose: a fault whose
  // scope cannot be resolved widens the recording to every topic, which would let the
  // late fault's topic into the bag for a reason that has nothing to do with the cap.
  for (int i = 0; i < 40; ++i) {
    const std::string filler = "CAP_FILLER_" + std::string(i < 10 ? "0" : "") + std::to_string(i);
    storage_->report_fault_event(filler, fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                                 "cap filler", "/cap_primary_source", clock.now().nanoseconds(), debounce);
    capture.on_fault_confirmed(filler);
  }
  capture.on_fault_confirmed("CAP_LATE");
  for (int i = 0; i < 30; ++i) {
    pub_primary->publish(msg);
    pub_late->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(wait_for_row("CAP_PRIMARY", std::chrono::milliseconds(12000)));
  auto row = storage_->get_rosbag_file("CAP_PRIMARY");
  ASSERT_TRUE(row.has_value());
  EXPECT_FALSE(storage_->get_rosbag_file("CAP_LATE").has_value()) << "the cap is supposed to withhold the lookup key";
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
  EXPECT_NO_THROW(capture.on_fault_confirmed("ODD_THROW"));
  ASSERT_GT(odd_storage.store_attempts, 0u) << "the store was never reached, so nothing was caught";

  EXPECT_FALSE(odd_storage.get_rosbag_file("ODD_THROW").has_value());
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
  storage_ptr->report_fault_event("RECONFIRMED", fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                                  "reconfirmed", "/reconfirm_source", clock.now().nanoseconds(),
                                  ros2_medkit_fault_manager::DebounceConfig{});

  RosbagCapture capture(node_.get(), storage_ptr, rosbag_config, snapshot_config);
  capture.start();

  std_msgs::msg::String msg;
  msg.data = "payload";
  for (int i = 0; i < 20; ++i) {
    pub->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  capture.on_fault_confirmed("RECONFIRMED");
  const size_t after_first = storage_ptr->lookups;

  constexpr int kRepeats = 20;
  for (int i = 0; i < kRepeats; ++i) {
    capture.on_fault_confirmed("RECONFIRMED");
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
      capture.on_fault_confirmed("PLUGIN_RACE_" + std::to_string(n++));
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
    if (storage_->get_rosbag_file("PLUGIN_RACE_" + std::to_string(i)).has_value()) {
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
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "test_rosbag_capture",
                                                  RetentionWorker::Mode::kInline, &storage);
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

TEST(RosbagCapture, FloorPassKeepsDisplacedBoundRecordingCharged) {
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("floor_displaced_node");
  InMemoryFaultStorage storage;
  const auto base = std::filesystem::temp_directory_path() / ("floor_displaced_" + std::to_string(::getpid()));
  const auto root = base / "bags";
  const auto hidden = base / "old_bags";
  const auto bag = root / "fault_FLOOR_HIDDEN_1";
  std::filesystem::create_directories(bag);
  std::ofstream(bag / "data.mcap") << "payload";
  RosbagFileInfo row;
  row.fault_code = "FLOOR_HIDDEN";
  row.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(bag.string());
  row.file_path = bag.string();
  row.format = "mcap";
  row.size_bytes = 7;
  row.created_at_ns = 1;
  seed_rosbag_rows(storage, {row});

  RosbagConfig config;
  config.enabled = false;
  config.storage_path = root.string();
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "test_rosbag_capture",
                                                  RetentionWorker::Mode::kInline, &storage);
  worker->remember_directory(bag.string(), true);
  auto retention =
      std::make_shared<RosbagRetention>(storage, RosbagRetentionLimits{}, test_log_sink(), "test_rosbag_capture");
  ros2_medkit_fault_manager::core::FlatParams params;
  params["min_free_disk_mb"] = int64_t{1} << 40;
  auto parsed = ros2_medkit_fault_manager::core::RetentionPolicy::parse(params);
  EXPECT_TRUE(parsed.errors.empty());
  retention->set_policy(ros2_medkit_fault_manager::core::RetentionMode::kConfigured,
                        std::make_shared<const ros2_medkit_fault_manager::core::RetentionPolicy>(*parsed.policy));
  {
    RosbagCapture capture(node.get(), &storage, config, SnapshotConfig{}, retention, worker);
    std::filesystem::rename(root, hidden);
    std::filesystem::create_directory(root);
    worker->post("floor", [&capture]() {
      capture.run_floor_pass("", 0);
    });
    const auto pending = storage.get_pending_rosbag_removals();
    EXPECT_EQ(pending.size(), 1u) << "the bare mount made the original bag look genuinely absent";
    EXPECT_FALSE(storage.get_rosbag_file("FLOOR_HIDDEN").has_value());
    std::filesystem::remove(root);
    std::filesystem::rename(hidden, root);
    worker->retry_removals();
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
    EXPECT_FALSE(std::filesystem::exists(bag));
  }
  node.reset();
  rclcpp::shutdown();
  std::error_code ec;
  std::filesystem::remove_all(base, ec);
}

TEST_F(RosbagCaptureIntegrationTest, OpenTimeFloorRejectsDisplacedCandidate) {
  const auto root = temp_dir_ / "floor_admission";
  const auto hidden = temp_dir_ / "floor_admission_hidden";
  const auto old_path = root / "fault_OLD_1";
  ASSERT_TRUE(std::filesystem::create_directories(old_path));
  std::ofstream(old_path / "data.mcap") << "payload";
  RosbagFileInfo old;
  old.fault_code = "OLD";
  old.recording_id = "fault_OLD_1";
  old.file_path = old_path.string();
  old.format = "mcap";
  old.size_bytes = 7;
  old.created_at_ns = 1;
  seed_rosbag_rows(*storage_, {old});
  for (const auto & code : {"OLD", "NEW"}) {
    storage_->report_fault_event(code, fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "floor",
                                 "/node", 1000, ros2_medkit_fault_manager::DebounceConfig{});
  }
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "floor_admission", RetentionWorker::Mode::kInline,
                                                  storage_.get());
  ASSERT_TRUE(worker->remember_directory(old.file_path, true));
  auto retention =
      std::make_shared<RosbagRetention>(*storage_, RosbagRetentionLimits{}, test_log_sink(), "floor_admission");
  ros2_medkit_fault_manager::core::FlatParams params;
  params["min_free_disk_mb"] = int64_t{1} << 40;
  auto parsed = ros2_medkit_fault_manager::core::RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  retention->set_policy(ros2_medkit_fault_manager::core::RetentionMode::kConfigured,
                        std::make_shared<const ros2_medkit_fault_manager::core::RetentionPolicy>(*parsed.policy));
  auto config = create_rosbag_config();
  config.storage_path = root.string();
  config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), config, create_snapshot_config(), retention, worker);
  std::filesystem::rename(root, hidden);
  ASSERT_TRUE(std::filesystem::create_directory(root));
  bool opened = false;
  capture.set_before_writer_open_hook_for_test([&](const std::string &) {
    opened = true;
  });
  capture.start();
  fill_buffer("/floor_displaced_admission");
  capture.on_fault_confirmed("NEW");
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(opened) << "the displaced recording cannot reclaim space on the measured volume";
  EXPECT_FALSE(storage_->get_rosbag_file("NEW").has_value());
  capture.stop();
}

TEST_F(RosbagCaptureIntegrationTest, OpenTimeFloorRejectsSameDeviceReplacement) {
  const auto root = temp_dir_ / "floor_replacement";
  const auto old_path = root / "fault_OLD_1";
  const auto hidden = root / "held_old";
  ASSERT_TRUE(std::filesystem::create_directories(old_path));
  std::ofstream(old_path / "data.mcap") << "payload";
  RosbagFileInfo old;
  old.fault_code = "OLD";
  old.recording_id = "fault_OLD_1";
  old.file_path = old_path.string();
  old.format = "mcap";
  old.size_bytes = 7;
  old.created_at_ns = 1;
  seed_rosbag_rows(*storage_, {old});
  for (const auto & code : {"OLD", "NEW"}) {
    storage_->report_fault_event(code, fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "floor",
                                 "/node", 1000, ros2_medkit_fault_manager::DebounceConfig{});
  }
  auto worker = std::make_shared<RetentionWorker>(test_log_sink(), "floor_replacement", RetentionWorker::Mode::kInline,
                                                  storage_.get());
  ASSERT_TRUE(worker->remember_directory(old.file_path, true));
  auto retention =
      std::make_shared<RosbagRetention>(*storage_, RosbagRetentionLimits{}, test_log_sink(), "floor_replacement");
  ros2_medkit_fault_manager::core::FlatParams params;
  params["min_free_disk_mb"] = int64_t{1} << 40;
  auto parsed = ros2_medkit_fault_manager::core::RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  retention->set_policy(ros2_medkit_fault_manager::core::RetentionMode::kConfigured,
                        std::make_shared<const ros2_medkit_fault_manager::core::RetentionPolicy>(*parsed.policy));
  auto config = create_rosbag_config();
  config.storage_path = root.string();
  config.duration_after_sec = 0.0;
  RosbagCapture capture(node_.get(), storage_.get(), config, create_snapshot_config(), retention, worker);
  std::filesystem::rename(old_path, hidden);
  ASSERT_TRUE(std::filesystem::create_directory(old_path));
  std::ofstream(old_path / "sentinel") << "keep";
  bool opened = false;
  capture.set_before_writer_open_hook_for_test([&](const std::string &) {
    opened = true;
  });
  capture.start();
  fill_buffer("/floor_replaced_admission");
  capture.on_fault_confirmed("NEW");
  capture.wait_for_stored_recordings();
  EXPECT_FALSE(opened) << "the substituted directory cannot reclaim the original recording's bytes";
  EXPECT_FALSE(storage_->get_rosbag_file("NEW").has_value());
  EXPECT_TRUE(std::filesystem::exists(old_path / "sentinel"));
  capture.stop();
}
