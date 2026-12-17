// Copyright 2026 bburda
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

#include "ros2_medkit_fault_manager/retention_worker.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <random>
#include <stdexcept>
#include <system_error>

namespace ros2_medkit_fault_manager {

namespace {

void check(int result) {
  if (result == -1) {
    throw std::system_error(errno, std::generic_category());
  }
}

struct CloseDir {
  void operator()(DIR * dir) const {
    ::closedir(dir);
  }
};

using Directory = std::unique_ptr<DIR, CloseDir>;

// The configured parent may be a symlink, and unlinking needs search and write
// permission there, not a directory listing.
class StorageDirectory {
 public:
  explicit StorageDirectory(const std::filesystem::path & path) {
#ifdef O_PATH
    constexpr int access = O_PATH;
#elif defined(O_SEARCH)
    constexpr int access = O_SEARCH;
#else
    constexpr int access = O_RDONLY;
#endif
    fd_ = ::open(path.empty() ? "." : path.c_str(), access | O_DIRECTORY | O_CLOEXEC);
    check(fd_);
  }
  StorageDirectory(const StorageDirectory &) = delete;
  StorageDirectory & operator=(const StorageDirectory &) = delete;
  ~StorageDirectory() {
    ::close(fd_);
  }
  int fd() const {
    return fd_;
  }

 private:
  int fd_;
};

Directory open_directory(int parent, const char * name) {
  const int fd = ::openat(parent, name, O_RDONLY | O_CLOEXEC | O_DIRECTORY | O_NOFOLLOW);
  check(fd);
  Directory dir(::fdopendir(fd));
  if (!dir) {
    const auto error = errno;
    ::close(fd);
    throw std::system_error(error, std::generic_category());
  }
  return dir;
}

std::string directory_id(const struct stat & info, int parent, const char * name) {
  auto id = std::to_string(info.st_dev) + ":" + std::to_string(info.st_ino);
#if defined(__linux__) && defined(STATX_BTIME)
  struct statx extra {};
  if (::statx(parent, name, AT_SYMLINK_NOFOLLOW, STATX_BTIME, &extra) == 0 && (extra.stx_mask & STATX_BTIME) != 0) {
    id += ":" + std::to_string(extra.stx_btime.tv_sec) + ":" + std::to_string(extra.stx_btime.tv_nsec);
  }
#else
  (void)parent;
  (void)name;
#ifdef __APPLE__
  id += ":" + std::to_string(info.st_birthtimespec.tv_sec) + ":" + std::to_string(info.st_birthtimespec.tv_nsec);
#endif
#endif
  return id;
}

std::string directory_id(int fd) {
  struct stat info {};
  check(::fstat(fd, &info));
  return directory_id(info, fd, ".");
}

// Never resolve the original absolute path again during traversal. A rename can
// move an open directory, but cannot redirect these operations to its replacement.
void remove_empty(int parent, const char * name, int opened) {
  struct stat expected {};
  struct stat actual {};
  check(::fstat(opened, &expected));
  check(::fstatat(parent, name, &actual, AT_SYMLINK_NOFOLLOW));
  if (actual.st_dev != expected.st_dev || actual.st_ino != expected.st_ino) {
    throw std::runtime_error("recording directory changed during removal");
  }
  check(::unlinkat(parent, name, AT_REMOVEDIR));
}

void empty_directory(DIR * dir) {
  const int parent = ::dirfd(dir);
  for (;;) {
    errno = 0;
    const auto * entry = ::readdir(dir);
    if (!entry) {
      if (errno != 0) {
        throw std::system_error(errno, std::generic_category());
      }
      break;
    }
    const auto * name = entry->d_name;
    if (std::strcmp(name, ".") == 0 || std::strcmp(name, "..") == 0) {
      continue;
    }
    struct stat child {};
    check(::fstatat(parent, name, &child, AT_SYMLINK_NOFOLLOW));
    if (S_ISDIR(child.st_mode)) {
      auto sub = open_directory(parent, name);
      empty_directory(sub.get());
      remove_empty(parent, name, ::dirfd(sub.get()));
    } else {
      check(::unlinkat(parent, name, 0));
    }
  }
}

std::filesystem::path recording_path(const std::string & path) {
  const std::filesystem::path root(path);
  return root.has_filename() ? root : root.parent_path();
}

bool remove_pending(FaultStorage & storage, core::FreedRecording & recording) {
  const auto & path = recording.path;
  auto & progress = recording.removal_progress;
  // Let the kernel resolve the configured parent, including symlinks followed by "..".
  const auto root = recording_path(path);
  const auto name = root.filename().string();
  if (name.empty() || name == "." || name == "..") {
    throw std::runtime_error("invalid recording directory");
  }
  if (progress.rfind("missing:", 0) == 0) {
    // A lost commit reply must not downgrade this terminal phase and revisit
    // children. If the original parent changed or a directory returned, keep
    // the pending charge for manual verification.
    storage.set_rosbag_removal_progress(path, progress);
    const StorageDirectory parent(root.parent_path());
    const auto expected = "missing:" + directory_id(parent.fd()) + "/";
    if (progress.rfind(expected, 0) != 0) {
      throw std::runtime_error("recording storage directory changed after it was missing");
    }
    struct stat returned {};
    if (::fstatat(parent.fd(), name.c_str(), &returned, AT_SYMLINK_NOFOLLOW) == 0) {
      throw std::runtime_error("recording directory returned after it was missing");
    }
    if (errno != ENOENT) {
      throw std::system_error(errno, std::generic_category());
    }
    return false;
  }
  const bool emptied = progress.rfind("empty:", 0) == 0;
  if (!progress.empty()) {
    // A live directory can have become inaccessible since its capture. Save the
    // earlier identity before even the parent lookup so a restart can still retry.
    // An empty phase whose commit reply was lost must also be persisted before rmdir.
    storage.set_rosbag_removal_progress(path, progress);
  }
  const StorageDirectory parent(root.parent_path());
  const int base = parent.fd();
  const auto prefix = directory_id(base) + "/";
  const auto expected = emptied ? "empty:" + prefix : prefix;
  if (!progress.empty() && progress.rfind(expected, 0) != 0) {
    throw std::runtime_error("recording storage directory changed while removal was pending");
  }
  if (progress.empty() && recording.reason == core::RemovalReason::kRetry) {
    // The parent could be a different mounted volume. An absent path there does
    // not prove that the original directory was removed before the restart.
    throw std::runtime_error(
        "no saved directory identity; verify the original volume and remove its directory and pending metadata "
        "manually");
  }
  struct stat entry {};
  if (::fstatat(base, name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == -1) {
    if (errno != ENOENT) {
      throw std::system_error(errno, std::generic_category());
    }
    std::random_device random;
    const auto missing = "missing:" + prefix + std::to_string(random()) + ":" + std::to_string(random()) + ":" +
                         std::to_string(random()) + ":" + std::to_string(random());
    progress = missing;
    storage.set_rosbag_removal_progress(path, progress);
    return false;
  }
  const auto id = prefix + directory_id(entry, base, name.c_str());
  if (emptied) {
    if (progress != "empty:" + id) {
      return false;  // already removed and replaced before database finalization
    }
  } else {
    if (!progress.empty() && progress != id) {
      throw std::runtime_error("recording directory changed while removal was pending");
    }
    // Remember the observed identity even when the first database write fails.
    if (progress.empty()) {
      progress = id;
      storage.set_rosbag_removal_progress(path, id);
    }
  }
  // Bind even a directory that cannot yet be opened for reading. A rename during
  // the database write must not redirect traversal to a newly installed directory.
  auto dir = open_directory(base, name.c_str());
  const int fd = ::dirfd(dir.get());
  if (prefix + directory_id(fd) != id) {
    throw std::runtime_error("recording directory changed during removal");
  }
  if (!emptied) {
    empty_directory(dir.get());
    progress = "empty:" + id;
    storage.set_rosbag_removal_progress(path, progress);
  }
  remove_empty(base, name.c_str(), fd);
  return true;
}

void remove_bound_directory(const std::string & path, const std::string & expected_id) {
  const auto root = recording_path(path);
  const auto name = root.filename().string();
  if (name.empty() || name == "." || name == "..") {
    throw std::runtime_error("invalid recording directory");
  }
  const StorageDirectory parent(root.parent_path());
  const int base = parent.fd();
  const auto prefix = directory_id(base) + "/";
  if (expected_id.rfind(prefix, 0) != 0) {
    throw std::runtime_error("recording storage directory changed before discard");
  }
  struct stat entry {};
  check(::fstatat(base, name.c_str(), &entry, AT_SYMLINK_NOFOLLOW));
  const auto id = prefix + directory_id(entry, base, name.c_str());
  if (id != expected_id) {
    throw std::runtime_error("recording directory changed before discard");
  }
  auto dir = open_directory(base, name.c_str());
  const int fd = ::dirfd(dir.get());
  if (prefix + directory_id(fd) != expected_id) {
    throw std::runtime_error("recording directory changed during discard");
  }
  empty_directory(dir.get());
  remove_empty(base, name.c_str(), fd);
}

/// Why a recording went, as its log lines name it.
const char * removal_reason_name(core::RemovalReason reason) {
  switch (reason) {
    case core::RemovalReason::kCap:
      return "its max_bags";
    case core::RemovalReason::kQuota:
      return "max_total_storage_mb";
    case core::RemovalReason::kCleared:
      return "fault cleared";
    case core::RemovalReason::kHealed:
      return "fault healed";
    case core::RemovalReason::kStale:
      return "directory missing";
    case core::RemovalReason::kAgeActive:
      return "max_age_sec.active";
    case core::RemovalReason::kAgeHealed:
      return "max_age_sec.healed";
    case core::RemovalReason::kAgeCleared:
      return "max_age_sec.cleared";
    case core::RemovalReason::kFreeSpace:
      return "min_free_disk_mb";
    case core::RemovalReason::kRetry:
      return "retry";
    case core::RemovalReason::kClientDelete:
      return "DELETE";
  }
  return "unknown";
}

}  // namespace

void RetentionWorker::remember_directory(const std::string & path, bool opened_for_capture) {
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    const auto name = root.filename().string();
    struct stat entry {};
    if (::fstatat(parent.fd(), name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == 0 && S_ISDIR(entry.st_mode)) {
      const auto id = directory_id(parent.fd()) + "/" + directory_id(entry, parent.fd(), name.c_str());
      std::lock_guard<std::mutex> lock(mutex_);
      if (opened_for_capture) {
        live_directories_.insert_or_assign(path, id);
      } else {
        live_directories_.emplace(path, id);
      }
    }
  } catch (const std::system_error &) {
    // The first removal attempt will try to identify it again.
  }
}

void RetentionWorker::forget_directory(const std::string & path) {
  std::string remembered;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(path);
    if (known == live_directories_.end()) {
      return;
    }
    remembered = known->second;
  }
  // A stale cleanup may have waited behind a new capture at the same path.
  // Retire only the identity that was cached before the lookup; a registered
  // replacement and its directory remain available to that capture.
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    const auto name = root.filename().string();
    struct stat entry {};
    if (::fstatat(parent.fd(), name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == 0) {
      const auto current = directory_id(parent.fd()) + "/" + directory_id(entry, parent.fd(), name.c_str());
      if (current == remembered) {
        return;
      }
    } else if (errno != ENOENT && errno != ENOTDIR) {
      return;  // An inaccessible path is not proof that its cached directory is gone.
    }
  } catch (const std::system_error & e) {
    if (e.code().value() != ENOENT && e.code().value() != ENOTDIR) {
      return;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto known = live_directories_.find(path);
  if (known != live_directories_.end() && known->second == remembered) {
    live_directories_.erase(known);
  }
}

bool RetentionWorker::discard_recording(const std::string & path) {
  std::string expected_id;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto known = live_directories_.extract(path);
    if (!known.empty()) {
      expected_id = std::move(known.mapped());
    }
  }
  if (expected_id.empty()) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
               "Failed to discard recording '%s': no saved directory identity", path.c_str());
    return false;
  }
  try {
    remove_bound_directory(path, expected_id);
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Failed to discard recording '%s': %s", path.c_str(),
               e.what());
    return false;
  }
  return true;
}

std::unordered_set<std::string> RetentionWorker::hidden_removals(const std::vector<RosbagFileInfo> & pending) {
  std::unordered_set<std::string> hidden;
  for (const auto & row : pending) {
    const auto & progress = row.removal_progress;
    if (progress.empty() || progress.rfind("missing:", 0) == 0) {
      continue;
    }
    try {
      const auto path = recording_path(row.file_path);
      const StorageDirectory parent(path.parent_path());
      const auto prefix = directory_id(parent.fd()) + "/";
      const auto expected = progress.rfind("empty:", 0) == 0 ? "empty:" + prefix : prefix;
      // A renamed or recreated parent alone is not evidence that the files are hidden.
      struct stat entry {};
      if (progress.rfind(expected, 0) != 0 &&
          ::fstatat(parent.fd(), path.filename().c_str(), &entry, AT_SYMLINK_NOFOLLOW) == -1 && errno == ENOENT) {
        hidden.insert(row.file_path);
      }
    } catch (const std::system_error &) {
      // An inaccessible parent is not proof of a different volume. Keep the charge.
    }
  }
  return hidden;
}

bool RetentionWorker::pending_directory_found(const std::string & path, const std::string & progress) {
  if (progress.empty() || progress.rfind("missing:", 0) == 0) {
    return false;
  }
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    const auto name = root.filename().string();
    struct stat entry {};
    if (::fstatat(parent.fd(), name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISDIR(entry.st_mode)) {
      return false;
    }
    const auto id = directory_id(parent.fd()) + "/" + directory_id(entry, parent.fd(), name.c_str());
    return progress == id || progress == "empty:" + id;
  } catch (const std::system_error &) {
    return false;
  }
}

RetentionWorker::RetentionWorker(core::LogSink & log_sink, std::string logger_name, Mode mode, FaultStorage * storage)
  : log_sink_(log_sink), logger_name_(std::move(logger_name)), mode_(mode), storage_(storage) {
  if (storage_ == nullptr) {
    throw std::invalid_argument("RetentionWorker requires fault storage");
  }
  if (mode_ == Mode::kThread) {
    thread_ = std::thread([this]() {
      thread_loop();
    });
  }
}

RetentionWorker::~RetentionWorker() {
  // A destructor must not throw, and join() can.
  try {
    drain_and_stop();
  } catch (...) {
  }
}

void RetentionWorker::post(std::string kind, std::function<void()> job) {
  Job entry{std::move(kind), std::move(job)};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Retention worker stopped, dropped job: %s",
                 entry.kind.c_str());
      return;
    }
    if (mode_ == Mode::kThread) {
      queue_.push_back(std::move(entry));
      cv_.notify_one();
      return;
    }
  }
  run_job(entry);
}

void RetentionWorker::set_periodic(std::chrono::seconds interval, std::function<void()> job) {
  if (mode_ != Mode::kThread) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    periodic_ = std::move(job);
    periodic_interval_ = interval;
    periodic_due_ = Clock::now() + interval;
    ++periodic_version_;
    periodic_changed_ = true;
  }
  cv_.notify_one();
}

void RetentionWorker::clear_periodic() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!periodic_) {
      return;
    }
    periodic_ = nullptr;
    ++periodic_version_;
    periodic_changed_ = true;
  }
  cv_.notify_one();
}

uint64_t RetentionWorker::wakes() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return wakes_;
}

void RetentionWorker::drain_and_stop() {
  std::thread worker;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    worker = std::move(thread_);
  }
  cv_.notify_all();
  if (worker.joinable()) {
    worker.join();
  }
}

void RetentionWorker::thread_loop() {
  std::unique_lock<std::mutex> lock(mutex_);
  const auto ready = [this]() {
    return !queue_.empty() || stopping_ || periodic_changed_;
  };
  while (true) {
    // Even a one-shot clear must be retried if no floor or age sweep is configured.
    if (periodic_ || !retries_.empty()) {
      cv_.wait_until(lock, periodic_ ? std::min(periodic_due_, retry_due_) : retry_due_, ready);
    } else {
      cv_.wait(lock, ready);
    }
    ++wakes_;
    periodic_changed_ = false;
    if (!queue_.empty()) {
      Job job = std::move(queue_.front());
      queue_.pop_front();
      lock.unlock();
      run_job(job);
      lock.lock();
      continue;
    }
    if (stopping_) {
      return;
    }
    if (Clock::now() >= retry_due_) {
      lock.unlock();
      run_job({"removal retry", [this]() {
                 retry_removals();
               }});
      lock.lock();
      continue;
    }
    if (!periodic_ || Clock::now() < periodic_due_) {
      continue;
    }
    Job job{"periodic", periodic_};
    const uint64_t version = periodic_version_;
    lock.unlock();
    run_job(job);
    lock.lock();
    // Measured after the run: missed periods give one run, not one each.
    if (periodic_version_ == version) {
      periodic_due_ = Clock::now() + periodic_interval_;
    }
  }
}

void RetentionWorker::run_job(const Job & job) {
  try {
    job.run();
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kError, logger_name_, "Retention job failed: %s: %s", job.kind.c_str(),
               e.what());
  } catch (...) {
    core::logf(log_sink_, core::LogLevel::kError, logger_name_, "Retention job failed: %s: unknown exception",
               job.kind.c_str());
  }
  core::logf(log_sink_, core::LogLevel::kDebug, logger_name_, "retention job done: %s", job.kind.c_str());
}

void RetentionWorker::schedule_retry(const core::FreedRecording & recording, bool directory_gone) {
  std::lock_guard<std::mutex> lock(mutex_);
  retries_.push_back({recording, directory_gone});
  if (retries_.size() == 1) {
    retry_due_ = Clock::now() + std::chrono::minutes(1);
    periodic_changed_ = true;
    cv_.notify_one();
  }
}

void RetentionWorker::retry_removals() {
  std::vector<Retry> batch;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    batch.swap(retries_);
    retry_due_ = Clock::time_point::max();
  }
  for (const auto & retry : batch) {
    if (retry.directory_gone) {
      // The commit response might have been lost. Never unlink a path twice on a database retry.
      finish_removal(retry.recording);
    } else {
      remove_recording(retry.recording);
    }
  }
}

void RetentionWorker::finish_removal(const core::FreedRecording & recording) {
  if (storage_ && recording.reason != core::RemovalReason::kStale &&
      recording.reason != core::RemovalReason::kClientDelete) {
    try {
      storage_->finish_rosbag_removal(recording.path, recording.removal_progress);
    } catch (const std::exception & e) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Failed to finalize removal of '%s': %s",
                 recording.path.c_str(), e.what());
      schedule_retry(recording, true);
    }
  }
}

bool RetentionWorker::remove_recording(const core::FreedRecording & recording, bool log_success) {
  // Stale rows were removed only after the directory was found missing. A new
  // recording may have appeared at that path while this worker job was queued.
  if (recording.reason == core::RemovalReason::kStale) {
    forget_directory(recording.path);
    return true;
  }
  const bool pending = storage_ && recording.reason != core::RemovalReason::kStale &&
                       recording.reason != core::RemovalReason::kClientDelete;
  auto current = recording;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pending) {
      live_directories_.erase(recording.path);
    } else if (current.removal_progress.empty() && current.reason != core::RemovalReason::kRetry) {
      auto known = live_directories_.extract(recording.path);
      if (!known.empty()) {
        current.removal_progress = std::move(known.mapped());
      }
    }
  }
  bool removed = false;
  try {
    std::error_code ec;
    removed = pending ? remove_pending(*storage_, current) : std::filesystem::remove_all(recording.path, ec) != 0;
    if (ec) {
      throw std::system_error(ec);
    }
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Failed to remove recording '%s' (%s): %s",
               recording.path.c_str(), removal_reason_name(recording.reason), e.what());
    if (pending) {
      if (current.removal_progress.empty()) {
        current.reason = core::RemovalReason::kRetry;
      }
      schedule_retry(current, false);
    }
    return false;
  }
  // The floor must remeasure and stop on no increase even if the database needs a retry.
  if (pending) {
    // A storage check can remember this directory while the unlink runs, after
    // we extracted its original identity above. Retire only that identity: a
    // newly created recording at the same path must keep its own cache entry.
    const auto & progress = current.removal_progress;
    const auto removed_id = progress.rfind("empty:", 0) == 0 ? progress.substr(6) : progress;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(recording.path);
    if (known != live_directories_.end() && known->second == removed_id) {
      live_directories_.erase(known);
    }
  }
  if (pending) {
    finish_removal(current);
  }
  if (!removed || !log_success) {
    return true;
  }
  switch (recording.reason) {
    case core::RemovalReason::kQuota:
      core::logf(log_sink_, core::LogLevel::kInfo, logger_name_, "Deleted old bag '%s' to enforce storage limit",
                 recording.path.c_str());
      break;
    case core::RemovalReason::kStale:
      // A stale row is reaped because its directory went missing.
      break;
    case core::RemovalReason::kCap:
    case core::RemovalReason::kCleared:
    case core::RemovalReason::kHealed:
    case core::RemovalReason::kAgeActive:
    case core::RemovalReason::kAgeHealed:
    case core::RemovalReason::kAgeCleared:
    case core::RemovalReason::kFreeSpace:
    case core::RemovalReason::kRetry:
    case core::RemovalReason::kClientDelete:
      core::logf(log_sink_, core::LogLevel::kInfo, logger_name_, "Recording removed: %s (%s)",
                 recording.recording_id.c_str(), removal_reason_name(recording.reason));
      break;
  }
  return true;
}

void RetentionWorker::post_removals(std::string kind, std::vector<core::FreedRecording> recordings) {
  if (recordings.empty()) {
    return;
  }
  // The job runs on this worker, so the worker outlives it.
  post(std::move(kind), [this, recordings = std::move(recordings)]() {
    for (const auto & recording : recordings) {
      remove_recording(recording);
    }
  });
}

}  // namespace ros2_medkit_fault_manager
