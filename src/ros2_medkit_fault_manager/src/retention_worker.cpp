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
#include <nlohmann/json.hpp>
#include <stdio.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/fs.h>
#include <sys/inotify.h>
#elif defined(__APPLE__)
#include <sys/stdio.h>
#endif

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <stdexcept>
#include <system_error>
#include <vector>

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

void require_empty_directory(int fd) {
  const int listing_fd = ::dup(fd);
  check(listing_fd);
  Directory listing(::fdopendir(listing_fd));
  if (!listing) {
    const auto error = errno;
    ::close(listing_fd);
    throw std::system_error(error, std::generic_category());
  }
  ::rewinddir(listing.get());
  for (;;) {
    errno = 0;
    const auto * entry = ::readdir(listing.get());
    if (!entry) {
      if (errno != 0) {
        throw std::system_error(errno, std::generic_category());
      }
      return;
    }
    if (std::strcmp(entry->d_name, ".") != 0 && std::strcmp(entry->d_name, "..") != 0) {
      throw std::system_error(ENOTEMPTY, std::generic_category(), "recording directory acquired new children");
    }
  }
}

void rename_no_replace(int from_parent, const char * from, int to_parent, const char * to) {
#ifdef __linux__
  check(::renameat2(from_parent, from, to_parent, to, RENAME_NOREPLACE));
#elif defined(__APPLE__)
  check(::renameatx_np(from_parent, from, to_parent, to, RENAME_EXCL));
#else
  throw std::runtime_error("atomic directory isolation is unavailable on this platform");
#endif
}

uint64_t stable_hash(const std::string & input) {
  // FNV-1a is stable across processes and builds. Journal and intent contents
  // also check the full identity, so a collision cannot redirect a removal.
  uint64_t hash = 14695981039346656037ULL;
  for (const unsigned char byte : input) {
    hash = (hash ^ byte) * 1099511628211ULL;
  }
  return hash;
}

std::string isolation_name(const std::string & name, const std::string & id) {
  return "bag_" + std::to_string(stable_hash(name + "\n" + id));
}

Directory isolation_directory(int parent, bool create) {
  const auto name = ".ros2_medkit_removing_" + std::to_string(::geteuid());
  if (create && ::mkdirat(parent, name.c_str(), 0700) == -1 && errno != EEXIST) {
    throw std::system_error(errno, std::generic_category());
  }
  const int fd = ::openat(parent, name.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
  if (fd == -1 && !create && errno == ENOENT) {
    return {};
  }
  check(fd);
  Directory dir(::fdopendir(fd));
  if (!dir) {
    const auto error = errno;
    ::close(fd);
    throw std::system_error(error, std::generic_category());
  }
  struct stat info {};
  check(::fstat(fd, &info));
  if (info.st_uid != ::geteuid() || (info.st_mode & 0777) != 0700) {
    throw std::runtime_error("recording removal quarantine is not private to this process owner");
  }
  return dir;
}

// Directory flock covers a second process using the same storage root and
// database. No traversal starts until the private quarantine and its intent
// are durable; on a full volume the pending charge remains intact.
class IsolationLease {
 public:
  explicit IsolationLease(int parent) : parent_(parent), dir_(isolation_directory(parent, false)) {
    if (dir_) {
      check(::flock(::dirfd(dir_.get()), LOCK_EX));
    }
  }

  void ensure() {
    if (!dir_) {
      dir_ = isolation_directory(parent_, true);
      check(::flock(::dirfd(dir_.get()), LOCK_EX));
    }
  }

 private:
  int parent_;
  Directory dir_;
};

struct IsolationIntent {
  std::string name;
  std::string id;
  int version;
  int phase;
  std::string owner_id;
  size_t phase_offset;
};

IsolationIntent read_isolation_intent(int quarantine, const std::string & marker) {
  const int fd = ::openat(quarantine, marker.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
  check(fd);
  std::string data;
  try {
    struct stat info {};
    check(::fstat(fd, &info));
    if (!S_ISREG(info.st_mode) || info.st_size < 0 || info.st_size > 4096) {
      throw std::runtime_error("invalid recording removal intent size or type");
    }
    data.resize(static_cast<size_t>(info.st_size));
    size_t offset = 0;
    while (offset != data.size()) {
      const auto count = ::read(fd, data.data() + offset, data.size() - offset);
      check(static_cast<int>(count));
      if (count == 0) {
        throw std::runtime_error("truncated recording removal intent");
      }
      offset += static_cast<size_t>(count);
    }
  } catch (...) {
    ::close(fd);
    throw;
  }
  ::close(fd);
  const auto value = nlohmann::json::parse(data);
  const int version = value.at("version").get<int>();
  if (version != 2 && version != 3) {
    throw std::runtime_error("unsupported recording removal intent version");
  }
  const auto field = version == 2 ? "moved" : "phase";
  const int phase = value.at(field).get<int>();
  if (phase < 0 || phase > (version == 2 ? 1 : 2)) {
    throw std::runtime_error("invalid recording removal intent phase");
  }
  const auto key = std::string("\"") + field + "\":";
  const auto field_position = data.find(key);
  if (field_position == std::string::npos) {
    throw std::runtime_error("recording removal intent has no phase field");
  }
  const auto phase_offset = field_position + key.size();
  if (phase_offset >= data.size() || data[phase_offset] != ('0' + phase)) {
    throw std::runtime_error("invalid recording removal intent phase encoding");
  }
  auto owner_id = value.at("owner_id").get<std::string>();
  const bool charged = value.at("charged").get<bool>();
  if (owner_id.empty()) {
    throw std::runtime_error("recording removal intent has no owner");
  }
  if (!charged) {
    throw std::runtime_error("recording removal intent has no pending row or journal");
  }
  return {value.at("name").get<std::string>(),
          value.at("directory_id").get<std::string>(),
          version,
          phase,
          std::move(owner_id),
          phase_offset};
}

IsolationIntent check_isolation_marker(int quarantine, const std::string & label, const std::string & name,
                                       const std::string & id, const std::string & owner = {}) {
  const auto value = read_isolation_intent(quarantine, label + ".intent");
  if (value.name != name || value.id != id || isolation_name(name, id) != label ||
      (!owner.empty() && value.owner_id != owner)) {
    throw std::runtime_error("recording removal intent identifies another directory");
  }
  return value;
}

void persist_isolation_phase(int quarantine, const std::string & marker, const IsolationIntent & intent,
                             const struct stat & marker_info, int phase) {
  if (intent.phase >= phase) {
    return;
  }
  const int fd = ::openat(quarantine, marker.c_str(), O_WRONLY | O_CLOEXEC | O_NOFOLLOW);
  check(fd);
  try {
    struct stat opened {};
    check(::fstat(fd, &opened));
    if (opened.st_dev != marker_info.st_dev || opened.st_ino != marker_info.st_ino) {
      throw std::runtime_error("recording removal intent changed before phase update");
    }
    const char digit = static_cast<char>('0' + phase);
    const auto written = ::pwrite(fd, &digit, 1, static_cast<off_t>(intent.phase_offset));
    if (written == -1) {
      throw std::system_error(errno, std::generic_category());
    }
    if (written != 1) {
      throw std::runtime_error("short write of recording removal phase");
    }
    check(::fsync(fd));
  } catch (...) {
    ::close(fd);
    throw;
  }
  check(::close(fd));
}

bool isolation_marker_present(int parent, const std::string & name, const std::string & id) {
  auto dir = isolation_directory(parent, false);
  if (!dir) {
    return false;
  }
  const auto label = isolation_name(name, id);
  struct stat marker {};
  if (::fstatat(::dirfd(dir.get()), (label + ".intent").c_str(), &marker, AT_SYMLINK_NOFOLLOW) == -1) {
    if (errno == ENOENT) {
      return false;
    }
    throw std::system_error(errno, std::generic_category());
  }
  check_isolation_marker(::dirfd(dir.get()), label, name, id);
  return true;
}

enum class IsolationResult { kNone, kRemoved };

void empty_directory(DIR * dir);

IsolationResult recover_isolation(int parent, const std::string & name, const std::string & id,
                                  const std::string & owner, const std::function<void()> & after_empty = {},
                                  bool traversal_complete = false) {
  auto dir = isolation_directory(parent, false);
  if (!dir) {
    return IsolationResult::kNone;
  }
  const int quarantine = ::dirfd(dir.get());
  const auto label = isolation_name(name, id);
  const auto marker = label + ".intent";
  struct stat intent {};
  if (::fstatat(quarantine, marker.c_str(), &intent, AT_SYMLINK_NOFOLLOW) == -1) {
    if (errno == ENOENT) {
      return IsolationResult::kNone;
    }
    throw std::system_error(errno, std::generic_category());
  }
  const auto intent_value = check_isolation_marker(quarantine, label, name, id, owner);
  if (intent_value.version == 3) {
    if (!after_empty) {
      throw std::runtime_error("recording removal recovery needs a pending-row completion step");
    }
    const auto slash = id.find('/');
    if (slash == std::string::npos) {
      throw std::runtime_error("invalid recording removal directory identity");
    }
    const auto matches = [&](const struct stat & info, int base, const char * entry) {
      return id.substr(0, slash + 1) + directory_id(info, base, entry) == id;
    };
    struct stat isolated {};
    if (::fstatat(quarantine, label.c_str(), &isolated, AT_SYMLINK_NOFOLLOW) == -1) {
      if (errno != ENOENT) {
        throw std::system_error(errno, std::generic_category());
      }
      if (intent_value.phase == 2) {
        // Keep terminal proof until the database releases the pending charge.
        // A failed finish must not reduce an empty phase to an ambiguous
        // missing public path on restart.
        struct stat public_entry {};
        if (::fstatat(parent, name.c_str(), &public_entry, AT_SYMLINK_NOFOLLOW) == 0) {
          if (matches(public_entry, parent, name.c_str())) {
            // An old terminal intent can outlive its row. Inode reuse on a
            // filesystem without birthtime must not finalize a newer bag.
            throw std::runtime_error("terminal recording removal intent conflicts with a visible directory");
          }
        } else if (errno != ENOENT) {
          throw std::system_error(errno, std::generic_category());
        }
        return IsolationResult::kRemoved;
      }
      if (intent_value.phase != 0) {
        throw std::runtime_error("isolated recording disappeared before durable removal");
      }
      struct stat public_entry {};
      check(::fstatat(parent, name.c_str(), &public_entry, AT_SYMLINK_NOFOLLOW));
      if (!matches(public_entry, parent, name.c_str())) {
        throw std::runtime_error("recording directory changed before isolation");
      }
      rename_no_replace(parent, name.c_str(), quarantine, label.c_str());
      const int sync_fd = ::openat(parent, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
      check(sync_fd);
      const int parent_synced = ::fsync(sync_fd);
      const int sync_error = errno;
      ::close(sync_fd);
      if (parent_synced != 0) {
        throw std::system_error(sync_error, std::generic_category());
      }
      check(::fsync(quarantine));
      return recover_isolation(parent, name, id, owner, after_empty, traversal_complete);
    }
    if (!matches(isolated, quarantine, label.c_str())) {
      // A replacement may have occupied the public name between the stat and
      // rename. Never recurse into it, even if returning its name is blocked.
      try {
        rename_no_replace(quarantine, label.c_str(), parent, name.c_str());
      } catch (...) {
      }
      throw std::runtime_error("recording directory changed during isolation");
    }
    if (intent_value.phase == 0) {
      persist_isolation_phase(quarantine, marker, intent_value, intent, 1);
    }
    auto opened = open_directory(quarantine, label.c_str());
    if (directory_id(::dirfd(opened.get())) != directory_id(isolated, quarantine, label.c_str())) {
      throw std::runtime_error("isolated recording changed before traversal");
    }
    if (intent_value.phase < 2) {
      if (traversal_complete) {
        // The database already committed its empty phase. A previous attempt
        // may have failed to advance this intent; newly added children are
        // never part of that completed traversal.
        require_empty_directory(::dirfd(opened.get()));
      } else {
        empty_directory(opened.get());
      }
      persist_isolation_phase(quarantine, marker, intent_value, intent, 2);
    } else {
      require_empty_directory(::dirfd(opened.get()));
    }
    // The intent now proves traversal completed even if this handoff fails.
    after_empty();
    remove_empty(quarantine, label.c_str(), ::dirfd(opened.get()));
    check(::fsync(quarantine));
    return IsolationResult::kRemoved;
  }
  struct stat isolated {};
  if (::fstatat(quarantine, label.c_str(), &isolated, AT_SYMLINK_NOFOLLOW) == 0) {
    const auto slash = id.find('/');
    if (slash == std::string::npos ||
        id.substr(0, slash + 1) + directory_id(isolated, quarantine, label.c_str()) != id) {
      // The public name was swapped before the rename. Return the replacement
      // only if its old name is free, while retaining the intent and charge.
      try {
        rename_no_replace(quarantine, label.c_str(), parent, name.c_str());
      } catch (...) {
      }
      throw std::runtime_error("recording directory changed during final removal");
    }
    // Both names can disappear after rmdir. Only the verified original inode
    // may make that absence a durable completed removal, including on retry.
    persist_isolation_phase(quarantine, marker, intent_value, intent, 1);
    if (::unlinkat(quarantine, label.c_str(), AT_REMOVEDIR) != 0) {
      const auto error = errno;
      if (error == ENOTEMPTY || error == EEXIST) {
        // A writer may have added a child after the empty check but before
        // isolation. Return that directory to its public name when possible.
        try {
          rename_no_replace(quarantine, label.c_str(), parent, name.c_str());
          const int sync_fd = ::openat(parent, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
          check(sync_fd);
          const int sync_result = ::fsync(sync_fd);
          const int sync_error = errno;
          ::close(sync_fd);
          if (sync_result != 0) {
            throw std::system_error(sync_error, std::generic_category());
          }
          check(::fsync(quarantine));
        } catch (const std::exception &) {
          // A replacement may own the public name. Keep the old contents in
          // quarantine with their charged intent for a later retry.
        }
      }
      throw std::system_error(error, std::generic_category());
    }
    check(::fsync(quarantine));
  } else if (errno != ENOENT) {
    throw std::system_error(errno, std::generic_category());
  } else {
    struct stat public_entry {};
    if (::fstatat(parent, name.c_str(), &public_entry, AT_SYMLINK_NOFOLLOW) == 0) {
      const auto slash = id.find('/');
      if (slash == std::string::npos ||
          id.substr(0, slash + 1) + directory_id(public_entry, parent, name.c_str()) != id) {
        throw std::runtime_error("recording removal intent has an unresolved replacement");
      }
      const int public_fd = ::openat(parent, name.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW);
      check(public_fd);
      try {
        require_empty_directory(public_fd);
      } catch (...) {
        ::close(public_fd);
        throw;
      }
      ::close(public_fd);
      // Publication means recursive cleanup already finished. Resume only
      // the identity-bound final removal; a newly added child must survive.
      rename_no_replace(parent, name.c_str(), quarantine, label.c_str());
      const int sync_fd = ::openat(parent, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
      check(sync_fd);
      const int parent_synced = ::fsync(sync_fd);
      const int sync_error = errno;
      ::close(sync_fd);
      if (parent_synced != 0) {
        throw std::system_error(sync_error, std::generic_category());
      }
      check(::fsync(quarantine));
      return recover_isolation(parent, name, id, owner, after_empty);
    }
    if (errno != ENOENT) {
      throw std::system_error(errno, std::generic_category());
    }
    if (intent_value.phase != 1) {
      // The intent may have been published before the source was renamed.
      // An absent source alone cannot prove that the old bytes were freed.
      throw std::runtime_error("recording removal intent has no durable isolation phase");
    }
  }
  check(::unlinkat(quarantine, marker.c_str(), 0));
  check(::fsync(quarantine));
  return IsolationResult::kRemoved;
}

void clear_completed_isolation(int parent, const std::string & name, const std::string & id,
                               const std::string & owner) {
  auto dir = isolation_directory(parent, false);
  if (!dir) {
    return;
  }
  const int quarantine = ::dirfd(dir.get());
  const auto label = isolation_name(name, id);
  const auto marker = label + ".intent";
  struct stat marker_info {};
  if (::fstatat(quarantine, marker.c_str(), &marker_info, AT_SYMLINK_NOFOLLOW) == -1) {
    if (errno == ENOENT) {
      return;
    }
    throw std::system_error(errno, std::generic_category());
  }
  const auto intent = check_isolation_marker(quarantine, label, name, id, owner);
  if (intent.version != 3 || intent.phase != 2) {
    return;
  }
  struct stat isolated {};
  if (::fstatat(quarantine, label.c_str(), &isolated, AT_SYMLINK_NOFOLLOW) == 0 || errno != ENOENT) {
    throw std::runtime_error("recording removal intent still has an isolated directory");
  }
  check(::unlinkat(quarantine, marker.c_str(), 0));
  check(::fsync(quarantine));
}

bool pending_matches_identity(const RosbagFileInfo & row, const std::string & id) {
  return row.directory_identity == id || row.removal_progress == id || row.removal_progress == "empty:" + id;
}

bool same_recording_path(const std::string & stored, const std::string & scanned);

void clear_orphan_isolations(const std::string & root_path, FaultStorage & storage,
                             const std::function<std::string()> & get_owner) {
  const StorageDirectory parent(root_path);
  IsolationLease lease(parent.fd());
  auto quarantine = isolation_directory(parent.fd(), false);
  if (!quarantine) {
    return;
  }
  std::optional<std::string> owner;
  std::optional<std::vector<RosbagFileInfo>> pending_rows;
  const int listing_fd = ::dup(::dirfd(quarantine.get()));
  check(listing_fd);
  Directory listing(::fdopendir(listing_fd));
  if (!listing) {
    const auto error = errno;
    ::close(listing_fd);
    throw std::system_error(error, std::generic_category());
  }
  ::rewinddir(listing.get());
  for (;;) {
    errno = 0;
    const auto * entry = ::readdir(listing.get());
    if (!entry) {
      if (errno != 0) {
        throw std::system_error(errno, std::generic_category());
      }
      return;
    }
    const std::string marker = entry->d_name;
    if (marker.rfind("bag_", 0) != 0 || marker.size() <= 11 || marker.substr(marker.size() - 7) != ".intent") {
      continue;
    }
    if (!owner) {
      owner = get_owner();
    }
    const auto label = marker.substr(0, marker.size() - 7);
    const auto intent = read_isolation_intent(::dirfd(quarantine.get()), marker);
    if (intent.name.empty() || intent.name == "." || intent.name == ".." ||
        intent.name.find('/') != std::string::npos) {
      throw std::runtime_error("invalid recording removal intent name");
    }
    if (intent.owner_id != *owner) {
      continue;  // A shared storage root may contain another database's removal.
    }
    check_isolation_marker(::dirfd(quarantine.get()), label, intent.name, intent.id, *owner);
    if (intent.version != 3 || intent.phase != 2) {
      continue;
    }
    const auto path = (std::filesystem::path(root_path) / intent.name).string();
    if (!pending_rows) {
      pending_rows = storage.get_pending_rosbag_removals();
    }
    const bool charged = std::any_of(pending_rows->begin(), pending_rows->end(), [&](const RosbagFileInfo & row) {
      return pending_matches_identity(row, intent.id) && same_recording_path(row.file_path, path);
    });
    if (!charged) {
      clear_completed_isolation(parent.fd(), intent.name, intent.id, *owner);
    }
  }
}

void publish_isolation_intent(int quarantine, const std::string & marker, const nlohmann::json & value) {
  std::random_device random;
  const auto temporary = ".intent_tmp_" + std::to_string(random()) + "_" + std::to_string(random());
  const int fd = ::openat(quarantine, temporary.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
  check(fd);
  const auto contents = value.dump();
  try {
    size_t offset = 0;
    while (offset != contents.size()) {
      const auto count = ::write(fd, contents.data() + offset, contents.size() - offset);
      check(static_cast<int>(count));
      if (count == 0) {
        throw std::runtime_error("short write of recording removal intent");
      }
      offset += static_cast<size_t>(count);
    }
    check(::fsync(fd));
  } catch (...) {
    ::close(fd);
    ::unlinkat(quarantine, temporary.c_str(), 0);
    throw;
  }
  ::close(fd);
  // Only a complete, synced intent becomes visible to restart recovery.
  try {
    check(::linkat(quarantine, temporary.c_str(), quarantine, marker.c_str(), 0));
    check(::fsync(quarantine));
  } catch (...) {
    ::unlinkat(quarantine, temporary.c_str(), 0);
    throw;
  }
  check(::unlinkat(quarantine, temporary.c_str(), 0));
  check(::fsync(quarantine));
}

// Persist the source identity before moving a charged recording into a
// descriptor-bound private directory. Retries can find it after a process exit.
void remove_bound_root(int parent, const char * name, int opened, const std::string & owner_id, IsolationLease & lease,
                       const std::function<void()> & after_empty, bool traversal_complete = false) {
  lease.ensure();
  const auto id = directory_id(parent) + "/" + directory_id(opened);
  if (recover_isolation(parent, name, id, owner_id, after_empty, traversal_complete) == IsolationResult::kRemoved) {
    return;
  }
  auto dir = isolation_directory(parent, true);
  const int quarantine = ::dirfd(dir.get());
  const auto label = isolation_name(name, id);
  publish_isolation_intent(
      quarantine, label + ".intent",
      {{"version", 3}, {"name", name}, {"directory_id", id}, {"phase", 0}, {"owner_id", owner_id}, {"charged", true}});
  if (recover_isolation(parent, name, id, owner_id, after_empty, traversal_complete) != IsolationResult::kRemoved) {
    throw std::runtime_error("recording removal intent did not complete");
  }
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
      struct stat opened {};
      check(::fstat(::dirfd(sub.get()), &opened));
      if (opened.st_dev != child.st_dev || opened.st_ino != child.st_ino) {
        throw std::runtime_error("recording child directory changed before traversal");
      }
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

std::string capture_root_key(const std::filesystem::path & path) {
  // Resolve every component in the kernel's order: a symlink before ".." can
  // lead to a different parent than a lexical collapse would choose.
  return std::filesystem::weakly_canonical(path.empty() ? std::filesystem::path(".") : path).string();
}

bool same_recording_path(const std::string & stored, const std::string & scanned) {
  const auto stored_path = recording_path(stored);
  const auto scanned_path = recording_path(scanned);
  if (stored_path.filename() != scanned_path.filename()) {
    return false;
  }
  // Compare the directories the kernel actually opens. Normalizing strings
  // across a symlink followed by ".." could name a different directory.
  const StorageDirectory stored_parent(stored_path.parent_path());
  const StorageDirectory scanned_parent(scanned_path.parent_path());
  return directory_id(stored_parent.fd()) == directory_id(scanned_parent.fd());
}

std::filesystem::path unstored_journal_path(const std::string & path) {
  return recording_path(path).string() + RetentionWorker::kUnstoredJournalSuffix;
}

std::filesystem::path fallback_journal_root() {
  return std::filesystem::path("/var/tmp") / (".ros2_medkit_unstored_" + std::to_string(::geteuid()));
}

std::filesystem::path fallback_journal_path(const std::string & path) {
  return fallback_journal_root() /
         ("bag_" + std::to_string(stable_hash(path)) + RetentionWorker::kUnstoredJournalSuffix);
}

std::string isolated_journal_prefix(const std::string & path) {
  return ".ros2_medkit_unstored_cleanup_" + std::to_string(stable_hash(path)) + "_";
}

std::vector<std::filesystem::path> journal_candidates(const std::string & path) {
  return {fallback_journal_path(path), unstored_journal_path(path)};
}

bool adjacent_journal_possible(int parent, const std::string & name) {
  errno = 0;
  const long limit = ::fpathconf(parent, _PC_NAME_MAX);
  if (limit < 0 && errno != 0) {
    throw std::system_error(errno, std::generic_category());
  }
  return limit < 0 || name.size() + std::strlen(RetentionWorker::kUnstoredJournalSuffix) <= static_cast<size_t>(limit);
}

void write_all(int fd, const std::string & data) {
  size_t offset = 0;
  while (offset != data.size()) {
    const auto count = ::write(fd, data.data() + offset, data.size() - offset);
    check(static_cast<int>(count));
    if (count == 0) {
      throw std::runtime_error("short write of unstored recording journal");
    }
    offset += static_cast<size_t>(count);
  }
}

class File {
 public:
  explicit File(int fd) : fd_(fd) {
    check(fd_);
  }
  File(const File &) = delete;
  File & operator=(const File &) = delete;
  ~File() {
    ::close(fd_);
  }
  int fd() const {
    return fd_;
  }

 private:
  int fd_;
};

struct UnstoredJournal {
  RosbagFileInfo row;
  std::string directory_id;
  std::string owner_id;
  bool emptied = false;
};

std::string random_owner_id() {
  std::random_device random;
  return std::to_string(random()) + ":" + std::to_string(random()) + ":" + std::to_string(random()) + ":" +
         std::to_string(random());
}

bool retry_owns_progress(const std::string & retry, const std::string & persisted) {
  if (retry == persisted) {
    return true;
  }
  if (persisted.empty()) {
    return !retry.empty();
  }
  if (retry == "empty:" + persisted) {
    return true;
  }
  return false;
}

bool owns_pending_recording(const core::FreedRecording & job, const RosbagFileInfo & row) {
  if (job.recording_id != row.recording_id || job.removal_progress.empty()) {
    return false;
  }
  auto identity = job.removal_progress;
  if (identity.rfind("empty:", 0) == 0) {
    identity.erase(0, 6);
  }
  if (row.removal_progress.empty()) {
    // A new pending row has no traversal phase yet. Its recorded directory
    // identity is the only durable way to distinguish it from an old job at
    // the same path (and recording basename).
    return !row.directory_identity.empty() && identity == row.directory_identity;
  }
  return retry_owns_progress(job.removal_progress, row.removal_progress) &&
         (row.directory_identity.empty() || identity == row.directory_identity ||
          job.removal_progress.rfind("missing:", 0) == 0);
}

class RemovalStorageFailure : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

void persist_removal_progress(FaultStorage & storage, const std::string & path, const std::string & progress) {
  try {
    storage.set_rosbag_removal_progress(path, progress);
  } catch (const std::exception & e) {
    throw RemovalStorageFailure(e.what());
  }
}

std::string journal_owner(FaultStorage & storage) {
  return storage.get_or_create_rosbag_journal_owner_id(random_owner_id());
}

nlohmann::json unstored_journal_contents(const RosbagFileInfo & row, const std::string & directory_id,
                                         const std::string & owner_id) {
  return {{"version", 1},
          {"fault_code", row.fault_code},
          {"recording_id", row.recording_id},
          {"file_path", row.file_path},
          {"format", row.format},
          {"duration_sec", row.duration_sec},
          {"size_bytes", row.size_bytes},
          {"created_at_ns", row.created_at_ns},
          {"directory_id", directory_id},
          {"owner_id", owner_id}};
}

UnstoredJournal read_unstored_journal(const std::filesystem::path & marker, int fd) {
  struct stat info {};
  check(::fstat(fd, &info));
  if (!S_ISREG(info.st_mode) || info.st_size < 0 || info.st_size > 65537) {
    throw std::runtime_error("invalid unstored recording journal size or type");
  }
  std::string contents(static_cast<size_t>(info.st_size), '\0');
  size_t offset = 0;
  while (offset != contents.size()) {
    const auto count = ::read(fd, contents.data() + offset, contents.size() - offset);
    check(static_cast<int>(count));
    if (count == 0) {
      throw std::runtime_error("truncated unstored recording journal");
    }
    offset += static_cast<size_t>(count);
  }
  const bool emptied = !contents.empty() && contents.back() == 'E';
  if (emptied) {
    contents.pop_back();
  }
  const auto parsed = nlohmann::json::parse(contents);
  if (parsed.at("version").get<int>() != 1) {
    throw std::runtime_error("unsupported unstored recording journal version");
  }
  UnstoredJournal result;
  result.row.fault_code = parsed.at("fault_code").get<std::string>();
  result.row.recording_id = parsed.at("recording_id").get<std::string>();
  result.row.file_path = parsed.at("file_path").get<std::string>();
  result.row.format = parsed.at("format").get<std::string>();
  result.row.duration_sec = parsed.at("duration_sec").get<double>();
  result.row.size_bytes = parsed.at("size_bytes").get<size_t>();
  result.row.created_at_ns = parsed.at("created_at_ns").get<int64_t>();
  result.directory_id = parsed.at("directory_id").get<std::string>();
  result.owner_id = parsed.at("owner_id").get<std::string>();
  result.emptied = emptied;
  std::error_code journal_error;
  std::error_code fallback_error;
  std::error_code marker_error;
  const auto expected = std::filesystem::absolute(unstored_journal_path(result.row.file_path), journal_error);
  const auto actual = std::filesystem::absolute(marker, marker_error);
  const auto fallback = std::filesystem::absolute(fallback_journal_path(result.row.file_path), fallback_error);
  const auto actual_name = actual.filename().string();
  const auto same_parent = [](const std::filesystem::path & a, const std::filesystem::path & b) {
    try {
      const StorageDirectory first(a);
      const StorageDirectory second(b);
      return directory_id(first.fd()) == directory_id(second.fd());
    } catch (const std::exception &) {
      return false;
    }
  };
  const bool adjacent =
      actual.filename() == expected.filename() && same_parent(actual.parent_path(), expected.parent_path());
  const bool fallback_match =
      actual.filename() == fallback.filename() && same_parent(actual.parent_path(), fallback.parent_path());
  const auto suffix_size = std::strlen(RetentionWorker::kUnstoredJournalSuffix);
  const bool isolated =
      actual_name.rfind(isolated_journal_prefix(result.row.file_path), 0) == 0 && actual_name.size() > suffix_size &&
      actual_name.compare(actual_name.size() - suffix_size, suffix_size, RetentionWorker::kUnstoredJournalSuffix) ==
          0 &&
      (same_parent(actual.parent_path(), expected.parent_path()) ||
       same_parent(actual.parent_path(), fallback.parent_path()));
  if (journal_error || fallback_error || marker_error || (!adjacent && !fallback_match && !isolated) ||
      result.directory_id.empty() || result.owner_id.empty()) {
    throw std::runtime_error("unstored recording journal names a different path");
  }
  return result;
}

void remove_unstored_journal(const std::string & path, const std::string & expected_id,
                             const std::string & expected_owner,
                             const std::function<void(const std::string &)> & before_isolation,
                             const std::filesystem::path & scanned_marker = {}) {
  bool fallback_removed = false;
  auto candidates = journal_candidates(path);
  if (!scanned_marker.empty() && std::find(candidates.begin(), candidates.end(), scanned_marker) == candidates.end()) {
    candidates.insert(candidates.begin(), scanned_marker);
  }
  for (const auto & marker : candidates) {
    try {
      // A fresh process normally has no private fallback directory. Its
      // absence means this candidate has no marker; the adjacent parent is
      // still opened below so a displaced recording fails closed.
      if (marker.parent_path() == fallback_journal_root()) {
        std::error_code root_error;
        if (!std::filesystem::exists(marker.parent_path(), root_error)) {
          if (root_error) {
            throw std::system_error(root_error);
          }
          continue;
        }
      }
      const StorageDirectory parent(marker.parent_path());
      File sync_dir(::openat(parent.fd(), ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC));
      check(::flock(sync_dir.fd(), LOCK_EX));
      std::error_code ec;
      if (!std::filesystem::exists(marker, ec)) {
        if (ec) {
          throw std::system_error(ec);
        }
        continue;
      }
      File file(::open(marker.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
      const auto journal = read_unstored_journal(marker, file.fd());
      if (journal.owner_id != expected_owner) {
        continue;
      }
      if (journal.row.file_path != path || journal.directory_id != expected_id) {
        throw std::runtime_error("unstored recording journal changed before cleanup");
      }
      if (before_isolation) {
        before_isolation(path);
      }
      const auto isolated_name =
          isolated_journal_prefix(path) + random_owner_id() + RetentionWorker::kUnstoredJournalSuffix;
      const auto original_name = marker.filename().string();
      rename_no_replace(parent.fd(), original_name.c_str(), parent.fd(), isolated_name.c_str());
      struct stat checked {};
      struct stat moved {};
      check(::fstat(file.fd(), &checked));
      check(::fstatat(parent.fd(), isolated_name.c_str(), &moved, AT_SYMLINK_NOFOLLOW));
      if (checked.st_dev != moved.st_dev || checked.st_ino != moved.st_ino) {
        try {
          rename_no_replace(parent.fd(), isolated_name.c_str(), parent.fd(), original_name.c_str());
          check(::fsync(sync_dir.fd()));
        } catch (const std::exception &) {
          // Keep the foreign journal under its scan-visible isolated name.
          check(::fsync(sync_dir.fd()));
        }
        throw std::runtime_error("unstored recording journal changed before cleanup isolation");
      }
      check(::fsync(sync_dir.fd()));
      check(::unlinkat(parent.fd(), isolated_name.c_str(), 0));
      check(::fsync(sync_dir.fd()));
      fallback_removed = marker.parent_path() == fallback_journal_root();
    } catch (const std::exception &) {
      if (!fallback_removed || marker.parent_path() == fallback_journal_root()) {
        throw;
      }
      // The durable fallback was cleared. An inaccessible or obstructed
      // adjacent name cannot prevent its pending row from finalizing.
    }
  }
}

void mark_unstored_journal_empty(const std::string & path, const std::string & expected_id,
                                 const std::string & expected_owner, bool allow_missing = false,
                                 bool adjacent_possible = true) {
  bool fallback_marked = false;
  bool found = false;
  for (const auto & marker : journal_candidates(path)) {
    if (!adjacent_possible && marker == unstored_journal_path(path)) {
      continue;  // A pre-upgrade basename can be valid while its suffixed marker cannot exist.
    }
    try {
      std::error_code ec;
      if (!std::filesystem::exists(marker, ec)) {
        if (ec) {
          throw std::system_error(ec);
        }
        continue;
      }
      File file(::open(marker.c_str(), O_RDWR | O_CLOEXEC | O_NOFOLLOW));
      const auto journal = read_unstored_journal(marker, file.fd());
      if (journal.owner_id != expected_owner) {
        continue;
      }
      if (journal.row.file_path != path || journal.directory_id != expected_id) {
        throw std::runtime_error("unstored recording journal changed before final removal");
      }
      if (!journal.emptied) {
        if (::lseek(file.fd(), 0, SEEK_END) == -1) {
          throw std::system_error(errno, std::generic_category());
        }
        write_all(file.fd(), "E");
        check(::fsync(file.fd()));
      }
      found = true;
      fallback_marked = marker == fallback_journal_path(path);
    } catch (const std::exception &) {
      if (!fallback_marked || marker == fallback_journal_path(path)) {
        throw;
      }
    }
  }
  if (!found && !allow_missing) {
    throw std::runtime_error("unstored recording journal is missing before final removal");
  }
}

struct JournalEvidence {
  bool present = false;
  bool emptied = false;
};

// A batch may remove hundreds of recordings from one root. Observe changes to
// isolated journal names while retaining one inventory, so each checked name
// still gets opened and validated without enumerating the whole root per bag.
class IsolatedJournalInventory {
 public:
  std::vector<std::string> matching(int parent_fd, const std::string & prefix) {
#ifdef __linux__
    struct stat identity {};
    check(::fstat(parent_fd, &identity));
    const auto key = std::make_pair(identity.st_dev, identity.st_ino);
    auto & root = roots_[key];
    if (!root) {
      root = std::make_unique<Root>();
      root->fd = ::inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
      if (root->fd >= 0) {
        const auto fd_path = "/proc/self/fd/" + std::to_string(parent_fd);
        root->watch = ::inotify_add_watch(root->fd, fd_path.c_str(),
                                          IN_CREATE | IN_DELETE | IN_MOVED_FROM | IN_MOVED_TO | IN_DELETE_SELF |
                                              IN_MOVE_SELF | IN_ONLYDIR);
      }
      root->valid = root->watch >= 0;
      root->names = scan(parent_fd);
    } else if (root->valid) {
      alignas(inotify_event) char events[16384];
      for (;;) {
        const auto count = ::read(root->fd, events, sizeof(events));
        if (count < 0 && errno == EAGAIN) {
          break;
        }
        if (count <= 0) {
          root->valid = false;
          break;
        }
        std::size_t offset = 0;
        while (offset < static_cast<std::size_t>(count)) {
          const auto * event = reinterpret_cast<const inotify_event *>(events + offset);
          if (event->mask & (IN_Q_OVERFLOW | IN_IGNORED | IN_DELETE_SELF | IN_MOVE_SELF)) {
            root->valid = false;
          } else if (event->len != 0 && event->wd == root->watch) {
            const std::string name(event->name);
            if (name.rfind(kPrefix, 0) == 0) {
              if (event->mask & (IN_CREATE | IN_MOVED_TO)) {
                root->names.insert(name);
              } else if (event->mask & (IN_DELETE | IN_MOVED_FROM)) {
                root->names.erase(name);
              }
            }
          }
          offset += sizeof(inotify_event) + event->len;
        }
      }
      if (!root->valid) {
        root->names = scan(parent_fd);
      }
    } else {
      root->names = scan(parent_fd);
    }
    const auto & names = root->names;
#else
    const auto names = scan(parent_fd);
#endif
    std::vector<std::string> matches;
    for (auto it = names.lower_bound(prefix); it != names.end() && it->rfind(prefix, 0) == 0; ++it) {
      matches.push_back(*it);
    }
    return matches;
  }

 private:
  static constexpr const char * kPrefix = ".ros2_medkit_unstored_cleanup_";
  static std::set<std::string> scan(int parent_fd) {
    const int listing_fd = ::dup(parent_fd);
    check(listing_fd);
    Directory listing(::fdopendir(listing_fd));
    if (!listing) {
      const auto error = errno;
      ::close(listing_fd);
      throw std::system_error(error, std::generic_category());
    }
    std::set<std::string> names;
    for (;;) {
      errno = 0;
      const auto * entry = ::readdir(listing.get());
      if (!entry) {
        if (errno != 0) {
          throw std::system_error(errno, std::generic_category());
        }
        return names;
      }
      const std::string name(entry->d_name);
      if (name.rfind(kPrefix, 0) == 0) {
        names.insert(name);
      }
    }
  }

#ifdef __linux__
  struct Root {
    ~Root() {
      if (fd >= 0) {
        ::close(fd);
      }
    }
    int fd{-1};
    int watch{-1};
    bool valid{false};
    std::set<std::string> names;
  };
  std::map<std::pair<dev_t, ino_t>, std::unique_ptr<Root>> roots_;
#endif
};

thread_local IsolatedJournalInventory * active_journal_inventory = nullptr;

class ScopedJournalInventory {
 public:
  ScopedJournalInventory() : previous_(active_journal_inventory) {
    if (!previous_) {
      active_journal_inventory = &inventory_;
    }
  }
  ~ScopedJournalInventory() {
    active_journal_inventory = previous_;
  }

 private:
  IsolatedJournalInventory inventory_;
  IsolatedJournalInventory * previous_;
};

JournalEvidence charged_journal_evidence(const std::string & path, const std::string & expected_id,
                                         const std::string & expected_owner, bool adjacent_possible,
                                         int adjacent_parent_fd) {
  JournalEvidence evidence;
  const auto adjacent_root = recording_path(path).parent_path();
  File adjacent_lock(::openat(adjacent_parent_fd, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC));
  check(::flock(adjacent_lock.fd(), LOCK_EX));
  const auto prefix = isolated_journal_prefix(path);
  const auto check_marker = [&](int parent_fd, const std::filesystem::path & logical_root, const std::string & name) {
    struct stat info {};
    if (::fstatat(parent_fd, name.c_str(), &info, AT_SYMLINK_NOFOLLOW) != 0) {
      if (errno == ENOENT) {
        return;
      }
      throw std::system_error(errno, std::generic_category());
    }
    if (info.st_uid != ::geteuid()) {
      return;
    }
    File file(::openat(parent_fd, name.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
    const auto journal = read_unstored_journal(logical_root / name, file.fd());
    if (journal.owner_id != expected_owner) {
      return;
    }
    if (journal.row.file_path != path || journal.directory_id != expected_id) {
      throw std::runtime_error("charged recording journal differs from pending identity");
    }
    evidence.present = true;
    evidence.emptied |= journal.emptied;
  };
  const auto scan_isolated = [&](int parent_fd, const std::filesystem::path & logical_root) {
    if (active_journal_inventory) {
      for (const auto & name : active_journal_inventory->matching(parent_fd, prefix)) {
        check_marker(parent_fd, logical_root, name);
      }
      return;
    }
    const int listing_fd = ::dup(parent_fd);
    check(listing_fd);
    Directory listing(::fdopendir(listing_fd));
    if (!listing) {
      const auto error = errno;
      ::close(listing_fd);
      throw std::system_error(error, std::generic_category());
    }
    for (;;) {
      errno = 0;
      const auto * entry = ::readdir(listing.get());
      if (!entry) {
        if (errno != 0) {
          throw std::system_error(errno, std::generic_category());
        }
        return;
      }
      const std::string name(entry->d_name);
      if (name.rfind(prefix, 0) == 0) {
        check_marker(parent_fd, logical_root, name);
      }
    }
  };
  if (adjacent_possible) {
    check_marker(adjacent_lock.fd(), adjacent_root,
                 recording_path(path).filename().string() + RetentionWorker::kUnstoredJournalSuffix);
  }
  scan_isolated(adjacent_lock.fd(), adjacent_root);
  const auto fallback_root = fallback_journal_root();
  if (fallback_root == adjacent_root) {
    check_marker(adjacent_lock.fd(), fallback_root, fallback_journal_path(path).filename().string());
    return evidence;
  }
  const int fallback_fd = ::open(fallback_root.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
  if (fallback_fd < 0) {
    if (errno == ENOENT) {
      return evidence;
    }
    throw std::system_error(errno, std::generic_category());
  }
  File fallback(fallback_fd);
  check(::flock(fallback.fd(), LOCK_EX));
  struct stat root_info {};
  check(::fstat(fallback.fd(), &root_info));
  if (root_info.st_uid != ::geteuid() || (root_info.st_mode & 0077) != 0) {
    throw std::runtime_error("fallback recording journal root is not private");
  }
  check_marker(fallback.fd(), fallback_root, fallback_journal_path(path).filename().string());
  scan_isolated(fallback.fd(), fallback_root);
  return evidence;
}

bool persist_missing_if_absent(FaultStorage & storage, core::FreedRecording & recording, int parent,
                               const std::string & name) {
  struct stat entry {};
  if (::fstatat(parent, name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == 0) {
    return false;
  }
  if (errno != ENOENT) {
    throw std::system_error(errno, std::generic_category());
  }
  std::random_device random;
  recording.removal_progress = "missing:" + directory_id(parent) + "/" + std::to_string(random()) + ":" +
                               std::to_string(random()) + ":" + std::to_string(random()) + ":" +
                               std::to_string(random());
  persist_removal_progress(storage, recording.path, recording.removal_progress);
  return true;
}

bool remove_pending(FaultStorage & storage, core::FreedRecording & recording, const std::string & owner_id) {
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
    persist_removal_progress(storage, path, progress);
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
  bool emptied = progress.rfind("empty:", 0) == 0;
  if (!progress.empty()) {
    // A live directory can have become inaccessible since its capture. Save the
    // earlier identity before even the parent lookup so a restart can still retry.
    // An empty phase whose commit reply was lost must also be persisted before rmdir.
    persist_removal_progress(storage, path, progress);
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
  if (!progress.empty() && !emptied && recording.reason == core::RemovalReason::kRetry) {
    // A previous process may have journaled the completed traversal while its
    // empty-phase database write failed. The configured capture root can have
    // changed, so reconcile the journal at this pending row's own parent.
    const bool adjacent_possible = adjacent_journal_possible(base, name);
    const auto evidence = charged_journal_evidence(path, progress, owner_id, adjacent_possible, base);
    if (!evidence.present && !isolation_marker_present(base, name, progress)) {
      throw std::runtime_error("bound retry has no durable traversal journal");
    }
    if (evidence.emptied) {
      progress = "empty:" + progress;
      persist_removal_progress(storage, path, progress);
      emptied = true;
    }
  }
  IsolationLease lease(base);
  const auto after_empty = [&](const std::string & bound_id) {
    return [&, bound_id]() {
      if (emptied) {
        return;
      }
      progress = "empty:" + bound_id;
      std::exception_ptr journal_failure;
      if (recording.reason == core::RemovalReason::kRetry) {
        const bool adjacent_possible = adjacent_journal_possible(base, name);
        try {
          mark_unstored_journal_empty(path, bound_id, owner_id, true, adjacent_possible);
        } catch (...) {
          journal_failure = std::current_exception();
        }
      }
      persist_removal_progress(storage, path, progress);
      emptied = true;
      if (journal_failure) {
        std::rethrow_exception(journal_failure);
      }
    };
  };
  if (!progress.empty()) {
    const auto bound_id = emptied ? progress.substr(6) : progress;
    if (recover_isolation(base, name, bound_id, owner_id, after_empty(bound_id), emptied) ==
        IsolationResult::kRemoved) {
      return true;
    }
  }
  struct stat entry {};
  if (::fstatat(base, name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == -1) {
    if (errno != ENOENT) {
      throw std::system_error(errno, std::generic_category());
    }
    if (emptied) {
      // The persisted empty phase already proves the old directory's contents
      // were removed. Keep that identity for finalization and never downgrade
      // it to a new missing token if the final rmdir reply was lost.
      return false;
    }
    if (!progress.empty()) {
      // An opened recording can be invisible while its volume is unavailable.
      // Its saved directory identity still owns the bytes; replacing it with a
      // missing token would lose the only proof needed to retry on remount.
      return false;
    }
    persist_missing_if_absent(storage, recording, base, name);
    return false;
  }
  const auto id = prefix + directory_id(entry, base, name.c_str());
  if (emptied) {
    if (progress != "empty:" + id) {
      // The old directory may have been renamed away and replaced. A visible
      // replacement does not prove that the original bytes were freed.
      throw std::runtime_error("recording directory changed after it was emptied");
    }
  } else {
    if (!progress.empty() && progress != id) {
      throw std::runtime_error("recording directory changed while removal was pending");
    }
    // Remember the observed identity even when the first database write fails.
    if (progress.empty()) {
      progress = id;
      persist_removal_progress(storage, path, id);
    }
  }
  // Bind even a directory that cannot yet be opened for reading. A rename during
  // the database write must not redirect traversal to a newly installed directory.
  auto dir = open_directory(base, name.c_str());
  const int fd = ::dirfd(dir.get());
  if (prefix + directory_id(fd) != id) {
    throw std::runtime_error("recording directory changed during removal");
  }
  remove_bound_root(base, name.c_str(), fd, owner_id, lease, after_empty(id), emptied);
  return true;
}

void remove_bound_directory(const std::string & path, const std::string & expected_id,
                            const std::function<void()> & after_empty, const std::string & owner_id) {
  const auto root = recording_path(path);
  const auto name = root.filename().string();
  if (name.empty() || name == "." || name == "..") {
    throw std::runtime_error("invalid recording directory");
  }
  const StorageDirectory parent(root.parent_path());
  const int base = parent.fd();
  IsolationLease lease(base);
  const auto prefix = directory_id(base) + "/";
  if (expected_id.rfind(prefix, 0) != 0) {
    throw std::runtime_error("recording storage directory changed before discard");
  }
  if (recover_isolation(base, name, expected_id, owner_id, after_empty) == IsolationResult::kRemoved) {
    return;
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
  remove_bound_root(base, name.c_str(), fd, owner_id, lease, after_empty);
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

bool RetentionWorker::remember_directory(const std::string & path, bool opened_for_capture, bool * newly_bound) {
  if (newly_bound) {
    *newly_bound = false;
  }
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    const auto name = root.filename().string();
    struct stat entry {};
    if (::fstatat(parent.fd(), name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == 0 && S_ISDIR(entry.st_mode)) {
      const auto parent_id = directory_id(parent.fd());
      const auto id = parent_id + "/" + directory_id(entry, parent.fd(), name.c_str());
      std::lock_guard<std::mutex> lock(mutex_);
      if (opened_for_capture) {
        // A new writer may reuse a stale cached name. Preserve the previous
        // identity until this writer's parent descriptor has been retained.
        // For a first writer, keep its proven identity even when dup fails so
        // the aborted bag can still be staged for identity-bound cleanup.
        const auto [binding, inserted] = live_directories_.try_emplace(path, id);
        (void)binding;
        if (newly_bound) {
          *newly_bound = inserted;
        }
        const auto key = capture_root_key(root.parent_path());
        auto & roots = capture_roots_[key];
        const auto known_root = std::find_if(roots.begin(), roots.end(), [&](const CaptureRoot & captured) {
          return captured.identity == parent_id;
        });
        if (known_root == roots.end()) {
          if (capture_parent_dup_for_test_) {
            capture_parent_dup_for_test_();
          }
          const int held = ::dup(parent.fd());
          check(held);
          try {
            roots.push_back(CaptureRoot{parent_id, held, capture_root_authoritative_});
          } catch (...) {
            ::close(held);
            throw;
          }
        } else if (capture_root_authoritative_) {
          known_root->authoritative = true;
        }
        live_directories_.insert_or_assign(path, id);
        if (newly_bound) {
          *newly_bound = true;
        }
      } else {
        live_directories_.emplace(path, id);
      }
      return true;
    }
  } catch (const std::exception &) {
    // The caller must not continue a newly opened capture without its binding.
  }
  return false;
}

bool RetentionWorker::has_remembered_directory(const std::string & path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return live_directories_.find(path) != live_directories_.end();
}

std::optional<std::string> RetentionWorker::remembered_directory_id(const std::string & path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto known = live_directories_.find(path);
  return known == live_directories_.end() ? std::nullopt : std::optional<std::string>(known->second);
}

bool RetentionWorker::matches_remembered_directory(const std::string & path) const {
  std::string expected;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(path);
    if (known == live_directories_.end()) {
      return false;
    }
    expected = known->second;
  }
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    const auto name = root.filename().string();
    struct stat entry {};
    return ::fstatat(parent.fd(), name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) == 0 && S_ISDIR(entry.st_mode) &&
           directory_id(parent.fd()) + "/" + directory_id(entry, parent.fd(), name.c_str()) == expected;
  } catch (const std::exception &) {
    return false;
  }
}

int RetentionWorker::open_remembered_directory(const std::string & path) const {
  const auto expected = remembered_directory_id(path);
  if (!expected) {
    return -1;
  }
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    const int fd = ::openat(parent.fd(), root.filename().c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) {
      return -1;
    }
    try {
      if (directory_id(parent.fd()) + "/" + directory_id(fd) == *expected) {
        return fd;
      }
    } catch (...) {
      ::close(fd);
      throw;
    }
    ::close(fd);
  } catch (const std::exception &) {
    // The path can disappear during a writer close or a storage remount.
  }
  return -1;
}

std::optional<bool> RetentionWorker::remembered_parent_matches(const std::string & path) const {
  std::string expected;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(path);
    if (known == live_directories_.end()) {
      return std::nullopt;
    }
    expected = known->second;
  }
  try {
    const StorageDirectory parent(recording_path(path).parent_path());
    return expected.rfind(directory_id(parent.fd()) + "/", 0) == 0;
  } catch (const std::exception &) {
    return false;
  }
}

void RetentionWorker::set_capture_root_authoritative(bool authoritative) {
  std::lock_guard<std::mutex> lock(mutex_);
  capture_root_authoritative_ = authoritative;
}

bool RetentionWorker::has_displaced_capture(const std::string & storage_root, bool for_store_marker) {
  std::optional<std::string> current_parent;
  std::string root_path;
  try {
    root_path = capture_root_key(recording_path(storage_root));
  } catch (const std::exception &) {
    // A temporarily inaccessible ancestor must not abort the pending/journal
    // handoff of the recording whose writer already opened the directory.
    return true;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (capture_roots_.find(root_path) == capture_roots_.end()) {
      return false;
    }
  }
  try {
    const StorageDirectory parent(recording_path(storage_root));
    current_parent = directory_id(parent.fd());
  } catch (const std::exception &) {
    // The old root can be temporarily absent. Its writer and pending identities
    // still decide whether this worker must wait for it.
  }
  RosbagInventory inventory;
  bool inventory_known = false;
  try {
    inventory = storage_->rosbag_inventory();
    inventory_known = true;
  } catch (const std::exception &) {
    // An unconfirmed inventory cannot authorize a new capture on a bare mount.
  }
  std::unordered_set<std::string> live_paths;
  std::unordered_map<std::string, std::string> pending_by_path;
  if (inventory_known) {
    for (const auto & row : inventory.live) {
      live_paths.insert(row.file_path);
    }
  }
  if (inventory_known) {
    for (const auto & row : inventory.pending) {
      pending_by_path.emplace(row.file_path,
                              row.removal_progress.empty() ? row.directory_identity : row.removal_progress);
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto known = capture_roots_.find(root_path);
  if (known == capture_roots_.end()) {
    return false;
  }
  bool displaced = false;
  auto & captures = known->second;
  for (auto it = captures.begin(); it != captures.end();) {
    const auto prefix = it->identity + "/";
    const bool live = std::any_of(live_directories_.begin(), live_directories_.end(), [&](const auto & directory) {
      return directory.second.rfind(prefix, 0) == 0;
    });
    const bool uncharged_live =
        std::any_of(live_directories_.begin(), live_directories_.end(), [&](const auto & directory) {
          if (directory.second.rfind(prefix, 0) != 0) {
            return false;
          }
          const bool stored = inventory_known && live_paths.count(directory.first) != 0;
          const auto pending_row = pending_by_path.find(directory.first);
          const bool staged =
              inventory_known && pending_row != pending_by_path.end() &&
              (pending_row->second == directory.second || pending_row->second == "empty:" + directory.second ||
               pending_row->second == "missing:" + directory.second);
          return !stored && !staged;
        });
    bool unbound_pending = false;
    const bool charged =
        std::any_of(inventory.pending.begin(), inventory.pending.end(), [&](const RosbagFileInfo & row) {
          try {
            if (capture_root_key(recording_path(row.file_path).parent_path()) != root_path) {
              return false;
            }
          } catch (const std::exception &) {
            return false;
          }
          const auto & progress = row.removal_progress.empty() ? row.directory_identity : row.removal_progress;
          if (progress.empty()) {
            unbound_pending = true;
          }
          return progress.empty() || progress.rfind(prefix, 0) == 0 || progress.rfind("empty:" + prefix, 0) == 0 ||
                 progress.rfind("missing:" + prefix, 0) == 0;
        });
    if (inventory_known && !live && !charged) {
      ::close(it->fd);
      it = captures.erase(it);
      continue;
    }
    displaced |= it->authoritative && (!current_parent || it->identity != *current_parent) &&
                 (for_store_marker || uncharged_live || unbound_pending || !inventory_known);
    ++it;
  }
  if (captures.empty()) {
    capture_roots_.erase(known);
  }
  return displaced;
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

bool RetentionWorker::discard_recording_locked(const std::string & path) {
  std::string expected_id;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(path);
    if (known != live_directories_.end()) {
      expected_id = known->second;
    }
  }
  if (expected_id.empty()) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
               "Failed to discard recording '%s': no saved directory identity", path.c_str());
    return false;
  }
  try {
    const auto & owner = journal_owner_id();
    std::lock_guard<std::mutex> isolation_lock(isolation_mutex_);
    remove_bound_directory(
        path, expected_id,
        [&]() {
          std::exception_ptr first_failure;
          try {
            mark_unstored_journal_empty(path, expected_id, owner);
          } catch (...) {
            first_failure = std::current_exception();
          }
          try {
            if (const auto pending = storage_->get_pending_rosbag_removal(path)) {
              if (pending->removal_progress == expected_id) {
                storage_->set_rosbag_removal_progress(path, "empty:" + expected_id);
              }
            }
          } catch (...) {
            if (!first_failure) {
              first_failure = std::current_exception();
            }
          }
          if (first_failure) {
            std::rethrow_exception(first_failure);
          }
        },
        owner);
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Failed to discard recording '%s': %s", path.c_str(),
               e.what());
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(path);
    if (known != live_directories_.end() && known->second == expected_id) {
      live_directories_.erase(known);
    }
  }
  return true;
}

bool RetentionWorker::journal_unstored_locked(const RosbagFileInfo & row, int & held_fd,
                                              const std::string & bound_identity) {
  std::string expected_id = bound_identity;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(row.file_path);
    if (expected_id.empty() && known != live_directories_.end()) {
      expected_id = known->second;
    }
  }
  if (expected_id.empty()) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
               "Cannot journal unstored recording '%s': no writer-bound directory identity", row.file_path.c_str());
    return false;
  }
  const auto marker = unstored_journal_path(row.file_path);
  const auto marker_name = marker.filename().string();
  const auto temporary_name = ".ros2_medkit_unstored_tmp_" + random_owner_id();
  try {
    // Keep the parent opened by the writer. A volume can disappear from its
    // public mount path before an uncertain database commit; a journal written
    // through this descriptor remains on the original volume for recovery.
    int parent_fd = -1;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto roots = capture_roots_.find(capture_root_key(marker.parent_path()));
      if (roots != capture_roots_.end()) {
        for (const auto & captured : roots->second) {
          if (expected_id.rfind(captured.identity + "/", 0) != 0) {
            continue;
          }
          parent_fd = ::openat(captured.fd, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
          if (parent_fd < 0) {
            parent_fd = ::dup(captured.fd);
          }
          break;
        }
      }
    }
    if (parent_fd < 0) {
      parent_fd = ::open(marker.parent_path().c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
      if (parent_fd < 0) {
        const StorageDirectory searchable(marker.parent_path());
        parent_fd = ::dup(searchable.fd());
      }
    }
    File parent(parent_fd);
    File parent_lock(::openat(parent.fd(), ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC));
    check(::flock(parent_lock.fd(), LOCK_EX));
    if (expected_id.rfind(directory_id(parent.fd()) + "/", 0) != 0) {
      throw std::runtime_error("writer-bound recording parent changed before journal publication");
    }
    if (!adjacent_journal_possible(parent.fd(), recording_path(row.file_path).filename().string())) {
      throw std::system_error(ENAMETOOLONG, std::generic_category());
    }
    const auto & owner = journal_owner_id();
    const auto contents = unstored_journal_contents(row, expected_id, owner);
    try {
      File file(
          ::openat(parent.fd(), temporary_name.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600));
      check(::flock(file.fd(), LOCK_EX));
      write_all(file.fd(), contents.dump());
      check(::fsync(file.fd()));
      // A hard link publishes a fully synced inode without replacing a previous
      // journal. An interrupted or short write leaves only an unpublished temp.
      check(::linkat(parent.fd(), temporary_name.c_str(), parent.fd(), marker_name.c_str(), 0));
      schedule_journal_retry(marker.parent_path().string());
      check(::fsync(parent.fd()));
      held_fd = ::dup(file.fd());
      check(held_fd);
    } catch (...) {
      ::unlinkat(parent.fd(), temporary_name.c_str(), 0);
      throw;
    }
    ::unlinkat(parent.fd(), temporary_name.c_str(), 0);
    return true;
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot journal unstored recording '%s': %s",
               row.file_path.c_str(), e.what());
    const auto * io = dynamic_cast<const std::system_error *>(&e);
    if (io == nullptr || (io->code().value() != EACCES && io->code().value() != EPERM && io->code().value() != EROFS &&
                          io->code().value() != ENOSPC && io->code().value() != ENOENT && io->code().value() != EIO &&
                          io->code().value() != EDQUOT && io->code().value() != ENAMETOOLONG)) {
      return false;
    }
    try {
      // The writer's volume may be read-only while the database reply is also
      // unavailable. A private journal on the host's temporary volume keeps
      // the original identity and charge recoverable across a process restart.
      const auto root = fallback_journal_root();
      if (::mkdir(root.c_str(), 0700) != 0 && errno != EEXIST) {
        throw std::system_error(errno, std::generic_category());
      }
      File parent(::open(root.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC));
      struct stat root_info {};
      check(::fstat(parent.fd(), &root_info));
      if (root_info.st_uid != ::geteuid() || (root_info.st_mode & 0077) != 0) {
        throw std::runtime_error("fallback recording journal is not private to this process owner");
      }
      const auto & owner = journal_owner_id();
      const auto fallback_marker = fallback_journal_path(row.file_path);
      const auto fallback_marker_name = fallback_marker.filename().string();
      const auto temporary = ".unstored_tmp_" + random_owner_id();
      const auto contents = unstored_journal_contents(row, expected_id, owner);
      File file(::openat(parent.fd(), temporary.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600));
      try {
        check(::flock(file.fd(), LOCK_EX));
        write_all(file.fd(), contents.dump());
        check(::fsync(file.fd()));
        bool published_here = false;
        {
          File parent_lock(::openat(parent.fd(), ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC));
          check(::flock(parent_lock.fd(), LOCK_EX));
          if (::linkat(parent.fd(), temporary.c_str(), parent.fd(), fallback_marker_name.c_str(), 0) == 0) {
            published_here = true;
          } else if (errno != EEXIST) {
            throw std::system_error(errno, std::generic_category());
          }
          check(::fsync(parent.fd()));
          check(::unlinkat(parent.fd(), temporary.c_str(), 0));
        }
        if (published_here) {
          // The published hard link still names this locked inode. Recovery
          // cannot consume it before the caller finishes the pending handoff.
          held_fd = ::dup(file.fd());
          check(held_fd);
          schedule_journal_retry(root.string());
          return true;
        }
      } catch (...) {
        ::unlinkat(parent.fd(), temporary.c_str(), 0);
        throw;
      }
      // Do not wait on a marker lease while holding the directory lock: a
      // recovery worker holds that lease before it checks the directory.
      File published(::openat(parent.fd(), fallback_marker_name.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
      check(::flock(published.fd(), LOCK_EX));
      const auto journal = read_unstored_journal(fallback_marker, published.fd());
      if (journal.row.file_path != row.file_path || journal.directory_id != expected_id || journal.owner_id != owner) {
        throw std::runtime_error("fallback recording journal belongs to another recording");
      }
      held_fd = ::dup(published.fd());
      check(held_fd);
      schedule_journal_retry(root.string());
      return true;
    } catch (const std::exception & fallback_error) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot write fallback journal for '%s': %s",
                 row.file_path.c_str(), fallback_error.what());
      return false;
    }
  }
}

RetentionWorker::UnstoredRemoval RetentionWorker::discard_unstored_recording(const RosbagFileInfo & row) {
  std::lock_guard<std::mutex> journal_lock(journal_mutex_);
  RosbagFileInfo bound = row;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = live_directories_.find(row.file_path);
    if (known != live_directories_.end()) {
      bound.removal_progress = known->second;
      if (bound.directory_identity.empty()) {
        bound.directory_identity = known->second;
      }
    }
  }
  int held_fd = -1;
  if (!journal_unstored_locked(row, held_fd)) {
    // The database can still own the removal when journal publication fails
    // (for example because the mount is read-only). Keep the bound charge and
    // retry after the directory becomes writable again.
    const auto hold_unconfirmed = [&]() {
      unconfirmed_unstored_[bound.file_path] = bound;
      schedule_journal_retry(recording_path(bound.file_path).parent_path().string());
      return UnstoredRemoval::kInDoubt;
    };
    if (bound.removal_progress.empty()) {
      return hold_unconfirmed();
    }
    RosbagChangeSet fallback;
    fallback.defer_removal = true;
    auto fresh = bound;
    fresh.removal_progress.clear();  // No journal means no traversal has begun.
    fallback.pending_insert.push_back(fresh);
    try {
      const auto applied = storage_->apply_rosbag_changes(fallback);
      if (std::find(applied.orphaned_paths.begin(), applied.orphaned_paths.end(), row.file_path) ==
          applied.orphaned_paths.end()) {
        return hold_unconfirmed();
      }
    } catch (const RosbagCommitInDoubt &) {
      try {
        const auto pending = storage_->get_pending_rosbag_removal(row.file_path);
        if (!pending || !pending->removal_progress.empty() || pending->directory_identity != bound.removal_progress) {
          return hold_unconfirmed();
        }
      } catch (const std::exception &) {
        return hold_unconfirmed();
      }
    } catch (const std::exception & e) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                 "Cannot stage recording '%s' after journal publication failed: %s", row.file_path.c_str(), e.what());
      return hold_unconfirmed();
    }
    schedule_retry({row.file_path, row.recording_id, core::RemovalReason::kRetry, bound.removal_progress, true}, false);
    return UnstoredRemoval::kPending;
  }
  File journal_lease(held_fd);
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(bound);
  try {
    const auto applied = storage_->apply_rosbag_changes(changes);
    if (std::find(applied.orphaned_paths.begin(), applied.orphaned_paths.end(), row.file_path) ==
        applied.orphaned_paths.end()) {
      try {
        remove_unstored_journal(row.file_path, bound.removal_progress, journal_owner_id(),
                                journal_cleanup_before_isolation_for_test_);
      } catch (const std::exception &) {
        // Recovery will inspect the conflicting live row before any unlink.
      }
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                 "Recording '%s' was not staged for removal: another live row owns its path", row.file_path.c_str());
      return UnstoredRemoval::kInDoubt;
    }
  } catch (const RosbagCommitInDoubt & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
               "Recording '%s' kept: pending-removal commit outcome is unknown: %s", row.file_path.c_str(), e.what());
    return UnstoredRemoval::kInDoubt;
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Could not stage recording '%s' for removal: %s",
               row.file_path.c_str(), e.what());
    if (discard_recording_locked(row.file_path)) {
      try {
        remove_unstored_journal(row.file_path, bound.removal_progress, journal_owner_id(),
                                journal_cleanup_before_isolation_for_test_);
        const auto root = recording_path(row.file_path);
        const StorageDirectory parent(root.parent_path());
        clear_completed_isolation(parent.fd(), root.filename().string(), bound.removal_progress, journal_owner_id());
      } catch (const std::exception & cleanup_error) {
        core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot clear unstored recording journal '%s': %s",
                   row.file_path.c_str(), cleanup_error.what());
      }
      return UnstoredRemoval::kRemoved;
    }
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
               "Recording '%s' awaits journal recovery after a failed discard", row.file_path.c_str());
    return UnstoredRemoval::kInDoubt;
  }
  // Every journal-backed discard uses the retry finalizer, which keeps the
  // charge until the marker itself is durably removed.
  core::FreedRecording removal{row.file_path, row.recording_id, core::RemovalReason::kRetry, bound.removal_progress};
  if (!remove_recording_locked(removal, false, nullptr, true)) {
    return UnstoredRemoval::kPending;
  }
  try {
    remove_unstored_journal(row.file_path, bound.removal_progress, journal_owner_id(),
                            journal_cleanup_before_isolation_for_test_);
    if (const auto current = storage_->get_pending_rosbag_removal(row.file_path)) {
      finish_removal(
          {current->file_path, current->recording_id, core::RemovalReason::kRetry, current->removal_progress});
    }
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot clear unstored recording journal '%s': %s",
               row.file_path.c_str(), e.what());
  }
  return UnstoredRemoval::kRemoved;
}

const std::string & RetentionWorker::journal_owner_id() {
  std::unique_lock<std::mutex> lock(journal_owner_mutex_);
  journal_owner_cv_.wait(lock, [this]() {
    return journal_owner_initialized_ || !journal_owner_loading_;
  });
  if (journal_owner_initialized_) {
    return journal_owner_id_;
  }
  journal_owner_loading_ = true;
  lock.unlock();
  std::string owner;
  try {
    // Storage implementations may acquire their own mutex before returning.
    // Do not hold the owner mutex across that call: another storage path can
    // already hold its mutex when it asks for the cached owner.
    owner = journal_owner(*storage_);
  } catch (...) {
    lock.lock();
    journal_owner_loading_ = false;
    lock.unlock();
    journal_owner_cv_.notify_all();
    throw;
  }
  lock.lock();
  journal_owner_id_.swap(owner);
  journal_owner_initialized_ = true;
  journal_owner_loading_ = false;
  lock.unlock();
  journal_owner_cv_.notify_all();
  return journal_owner_id_;
}

bool RetentionWorker::prepare_journal_owner() {
  try {
    journal_owner_id();
    return true;
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot prepare rosbag journal owner: %s", e.what());
    return false;
  }
}

bool RetentionWorker::recover_unstored(const std::string & storage_root) {
  std::lock_guard<std::mutex> journal_lock(journal_mutex_);
  std::error_code ec;
  const auto absolute_root = std::filesystem::absolute(storage_root, ec);
  if (ec) {
    return false;
  }
  const auto root_path = absolute_root.string();
  bool memory_charged = true;
  for (auto it = unconfirmed_unstored_.begin(); it != unconfirmed_unstored_.end();) {
    const auto & row = it->second;
    try {
      const auto live = storage_->get_rosbag_files_by_recording(row.recording_id);
      if (std::any_of(live.begin(), live.end(), [&](const RosbagFileInfo & current) {
            return current.file_path == row.file_path && !row.directory_identity.empty() &&
                   current.directory_identity == row.directory_identity;
          })) {
        it = unconfirmed_unstored_.erase(it);
        continue;
      }
      if (row.removal_progress.empty()) {
        memory_charged = false;
        ++it;
        continue;
      }
      auto pending = storage_->get_pending_rosbag_removal(row.file_path);
      if (!pending) {
        RosbagChangeSet changes;
        changes.defer_removal = true;
        auto fresh = row;
        fresh.removal_progress.clear();
        changes.pending_insert.push_back(fresh);
        try {
          storage_->apply_rosbag_changes(changes);
        } catch (const RosbagCommitInDoubt &) {
          // A readback decides both committed and aborted replies without
          // replaying an already committed transition.
        }
        pending = storage_->get_pending_rosbag_removal(row.file_path);
      }
      if (!pending || pending->directory_identity != row.removal_progress ||
          (!pending->removal_progress.empty() && pending->removal_progress != row.removal_progress)) {
        memory_charged = false;
        ++it;
        continue;
      }
      schedule_retry({row.file_path, row.recording_id, core::RemovalReason::kRetry, row.removal_progress, true}, false);
      it = unconfirmed_unstored_.erase(it);
    } catch (const std::exception &) {
      memory_charged = false;
      ++it;
    }
  }
  const bool root_exists = std::filesystem::exists(root_path, ec);
  if (ec) {
    return false;
  }
  // A journal written through a writer-held descriptor may still be on a
  // volume hidden behind this public path. Keep the retry armed until that
  // exact parent returns, even if the bare mount point has no markers to scan.
  bool all_charged = memory_charged && (!root_exists || !has_displaced_capture(root_path));
  bool marker_cleanup_pending = false;
  for (const auto & scan_root : std::set<std::string>{root_path, fallback_journal_root().string()}) {
    ec.clear();
    if (!std::filesystem::exists(scan_root, ec)) {
      if (ec) {
        all_charged = false;
      }
      continue;
    }
    if (scan_root == fallback_journal_root().string()) {
      try {
        File parent(::open(scan_root.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC));
        struct stat root_info {};
        check(::fstat(parent.fd(), &root_info));
        if (root_info.st_uid != ::geteuid() || (root_info.st_mode & 0077) != 0) {
          throw std::runtime_error("fallback recording journal is not private to this process owner");
        }
      } catch (const std::exception & e) {
        all_charged = false;
        core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot inspect fallback journal: %s", e.what());
        continue;
      }
    }
    for (std::filesystem::directory_iterator it(scan_root, ec), end; !ec && it != end; it.increment(ec)) {
      const auto marker = it->path();
      const auto name = marker.filename().string();
      const auto suffix_size = std::strlen(kUnstoredJournalSuffix);
      if (name.size() <= suffix_size ||
          name.compare(name.size() - suffix_size, suffix_size, kUnstoredJournalSuffix) != 0) {
        continue;
      }
      std::optional<UnstoredJournal> trusted_journal;
      try {
        struct stat marker_info {};
        if (::lstat(marker.c_str(), &marker_info) == -1) {
          if (errno == ENOENT) {
            continue;
          }
          throw std::system_error(errno, std::generic_category());
        }
        // The shared system temp directory can contain a 0600 journal from a
        // different OS account. Its contents cannot be inspected by this service.
        if (marker_info.st_uid != ::geteuid()) {
          continue;
        }
        // The publisher holds this inode from the hard-link publication through
        // discard and marker cleanup. A waiter must recheck the name after flock:
        // the marker may have disappeared or been replaced while it waited.
        File journal_file(::open(marker.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
        check(::flock(journal_file.fd(), LOCK_EX));
        struct stat locked_info {};
        check(::fstat(journal_file.fd(), &locked_info));
        if (::lstat(marker.c_str(), &marker_info) == -1) {
          if (errno == ENOENT) {
            continue;
          }
          throw std::system_error(errno, std::generic_category());
        }
        if (locked_info.st_dev != marker_info.st_dev || locked_info.st_ino != marker_info.st_ino) {
          throw std::runtime_error("unstored recording journal changed while awaiting its lease");
        }
        if (locked_info.st_uid != ::geteuid()) {
          continue;
        }
        auto journal = read_unstored_journal(marker, journal_file.fd());
        if (journal.owner_id != journal_owner_id()) {
          // The default storage root can be the shared system temp directory.
          // Another manager's database owns this recording and its journal.
          continue;
        }
        trusted_journal = journal;
        const auto root = recording_path(journal.row.file_path);
        const StorageDirectory parent(root.parent_path());
        const auto prefix = directory_id(parent.fd()) + "/";
        if (journal.directory_id.rfind(prefix, 0) != 0) {
          throw std::runtime_error("recording storage directory changed since journal was written");
        }
        const bool isolated = isolation_marker_present(parent.fd(), root.filename().string(), journal.directory_id);
        struct stat entry {};
        if (::fstatat(parent.fd(), root.filename().c_str(), &entry, AT_SYMLINK_NOFOLLOW) == -1) {
          if (errno != ENOENT) {
            throw std::system_error(errno, std::generic_category());
          }
          if (!isolated) {
            const auto pending_before_cleanup = storage_->get_pending_rosbag_removal(journal.row.file_path);
            const bool completed_pending =
                pending_before_cleanup && pending_before_cleanup->removal_progress == "empty:" + journal.directory_id;
            if (!journal.emptied && !completed_pending) {
              const bool charged = pending_before_cleanup &&
                                   pending_before_cleanup->recording_id == journal.row.recording_id &&
                                   (pending_before_cleanup->removal_progress.empty() ||
                                    pending_before_cleanup->removal_progress == journal.directory_id);
              if (charged) {
                if (pending_before_cleanup->removal_progress.empty()) {
                  storage_->set_rosbag_removal_progress(journal.row.file_path, journal.directory_id);
                }
                schedule_retry({journal.row.file_path, journal.row.recording_id, core::RemovalReason::kRetry,
                                journal.directory_id},
                               false);
                marker_cleanup_pending = true;
              } else {
                // No matching durable charge exists yet, so another capture
                // cannot safely use this storage until the original returns.
                all_charged = false;
              }
              continue;
            }
            // The original path is gone and no durable isolation owns it.
            try {
              remove_unstored_journal(journal.row.file_path, journal.directory_id, journal.owner_id,
                                      journal_cleanup_before_isolation_for_test_, marker);
              // A previous retry may have removed the bound directory while the
              // marker was obstructed. Clearing the restored marker completes
              // that handoff, so retire its already-emptied charge now.
              const auto current = storage_->get_pending_rosbag_removal(journal.row.file_path);
              if (current && current->removal_progress == "empty:" + journal.directory_id) {
                finish_removal({current->file_path, current->recording_id, core::RemovalReason::kRetry,
                                current->removal_progress});
              }
            } catch (const std::exception & e) {
              marker_cleanup_pending = true;
              core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                         "Cannot clear charged unstored recording journal '%s': %s", marker.c_str(), e.what());
            }
            continue;
          }
        }
        if (!isolated && prefix + directory_id(entry, parent.fd(), root.filename().c_str()) != journal.directory_id) {
          throw std::runtime_error("recording was replaced since journal was written");
        }

        const auto known = storage_->get_pending_rosbag_removal(journal.row.file_path);
        std::string progress;
        if (known) {
          progress = known->removal_progress;
          if (!progress.empty() && progress != journal.directory_id && progress != "empty:" + journal.directory_id) {
            throw std::runtime_error("pending recording identity differs from journal");
          }
        } else {
          const auto live = storage_->get_rosbag_files_by_recording(journal.row.recording_id);
          if (std::any_of(live.begin(), live.end(), [&](const RosbagFileInfo & row) {
                return row.file_path == journal.row.file_path;
              })) {
            throw std::runtime_error("a live row now owns the journaled path");
          }
          RosbagChangeSet changes;
          changes.defer_removal = true;
          auto staged = journal.row;
          staged.removal_progress = journal.emptied ? "empty:" + journal.directory_id : journal.directory_id;
          changes.pending_insert.push_back(staged);
          const auto applied = storage_->apply_rosbag_changes(changes);
          if (std::find(applied.orphaned_paths.begin(), applied.orphaned_paths.end(), journal.row.file_path) ==
              applied.orphaned_paths.end()) {
            throw std::runtime_error("journaled recording was not staged as pending");
          }
          progress = staged.removal_progress;
        }
        if (progress.empty() || (journal.emptied && progress == journal.directory_id)) {
          // A failed final rmdir must never turn a journaled empty directory
          // back into a recursive retry, even after a process restart.
          progress = journal.emptied ? "empty:" + journal.directory_id : journal.directory_id;
          storage_->set_rosbag_removal_progress(journal.row.file_path, progress);
        }
        // The durable pending row now charges the bytes and carries the bound identity.
        core::FreedRecording removal{journal.row.file_path, journal.row.recording_id, core::RemovalReason::kRetry,
                                     progress};
        bool removed = false;
        if (!has_removal_retry(removal.path, removal.removal_progress)) {
          removed = remove_recording_locked(removal, false, nullptr, true);
        }
        if (!removed && has_removal_retry(removal.path, "empty:" + journal.directory_id)) {
          // A failed database write after traversal leaves the advanced phase
          // only in the worker's retry. Persist it in the journal before the
          // marker can be cleared or the process can restart.
          mark_unstored_journal_empty(journal.row.file_path, journal.directory_id, journal.owner_id);
          storage_->set_rosbag_removal_progress(journal.row.file_path, "empty:" + journal.directory_id);
        }
        bool completed_retry = false;
        if (!removed) {
          std::lock_guard<std::mutex> lock(mutex_);
          completed_retry = std::any_of(retries_.begin(), retries_.end(), [&](const Retry & retry) {
            return retry.directory_gone && retry.recording.path == removal.path &&
                   retry_owns_progress(retry.recording.removal_progress, progress);
          });
        }
        if (!removed && !completed_retry) {
          // A queued retry still needs this journal to remember that a later
          // traversal completed if its empty-phase database write fails.
          continue;
        }
        // Even if unlinking the marker or syncing its parent fails, the pending
        // removal already has an owner; never leave charged bytes without a job.
        try {
          remove_unstored_journal(journal.row.file_path, journal.directory_id, journal.owner_id,
                                  journal_cleanup_before_isolation_for_test_, marker);
          if (const auto current = storage_->get_pending_rosbag_removal(journal.row.file_path)) {
            core::FreedRecording final{current->file_path, current->recording_id, core::RemovalReason::kRetry,
                                       current->removal_progress};
            if (removed || completed_retry) {
              // The marker is durably gone: release its charged row before quota
              // admission or the next queued store reads the inventory.
              finish_removal(final);
            }
          }
        } catch (const std::exception & e) {
          marker_cleanup_pending = true;
          core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                     "Cannot clear charged unstored recording journal '%s': %s", marker.c_str(), e.what());
        }
      } catch (const std::exception & e) {
        // The marker can be replaced or obstructed after a successful handoff.
        // Its contents are then unreadable, but a bound pending row in our own
        // database already carries the charge and removal identity. Keep its
        // removal scheduled without letting marker maintenance block a new bag.
        bool charged = false;
        try {
          if (trusted_journal) {
            // The owned journal was read through its verified inode. A public
            // replacement or unavailable old parent does not invalidate its
            // charge, but still must never authorize deletion of that name.
            const auto & journal = *trusted_journal;
            const auto pending = storage_->get_pending_rosbag_removal(journal.row.file_path);
            if (pending && pending->recording_id == journal.row.recording_id &&
                pending->created_at_ns == journal.row.created_at_ns) {
              std::string progress = pending->removal_progress;
              const auto & identity = journal.directory_id;
              if (progress.empty() || (journal.emptied && progress == identity)) {
                progress = journal.emptied ? "empty:" + identity : identity;
                try {
                  storage_->set_rosbag_removal_progress(journal.row.file_path, progress);
                } catch (const std::exception & write_error) {
                  core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                             "Cannot persist advanced journal phase for '%s': %s", journal.row.file_path.c_str(),
                             write_error.what());
                }
              }
              if (progress == identity || progress == "empty:" + identity) {
                if (!has_removal_retry(journal.row.file_path, progress)) {
                  schedule_retry(
                      {journal.row.file_path, journal.row.recording_id, core::RemovalReason::kRetry, progress}, false);
                }
                charged = true;
              }
            }
          }
          if (!charged) {
            if (scan_root == fallback_journal_root().string()) {
              throw std::runtime_error("fallback journal needs its original path from a valid marker");
            }
            const auto original = (marker.parent_path() / name.substr(0, name.size() - suffix_size)).string();
            for (const auto & row : storage_->get_pending_rosbag_removals()) {
              const auto & progress = row.removal_progress.empty() ? row.directory_identity : row.removal_progress;
              if (progress.find('/') == std::string::npos || !same_recording_path(row.file_path, original)) {
                continue;
              }
              std::error_code path_error;
              const auto status = std::filesystem::symlink_status(original, path_error);
              const bool public_name_gone = path_error == std::errc::no_such_file_or_directory ||
                                            (!path_error && status.type() == std::filesystem::file_type::not_found);
              if (!public_name_gone && !pending_directory_found(original, progress)) {
                continue;  // A replacement bag at this path cannot borrow the old row's charge.
              }
              if (!has_removal_retry(row.file_path, progress)) {
                schedule_retry({row.file_path, row.recording_id, core::RemovalReason::kRetry, progress}, false);
              }
              charged = true;
              break;
            }
          }
        } catch (const std::exception & lookup_error) {
          core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                     "Cannot inspect pending charge for unstored recording journal '%s': %s", marker.c_str(),
                     lookup_error.what());
        }
        if (charged) {
          marker_cleanup_pending = true;
          core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                     "Cannot clear charged unstored recording journal '%s'; retrying marker cleanup: %s",
                     marker.c_str(), e.what());
        } else {
          all_charged = false;
          core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                     "Cannot recover unstored recording journal '%s': %s", marker.c_str(), e.what());
        }
      }
    }
    if (ec) {
      all_charged = false;
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot enumerate unstored recordings in '%s': %s",
                 scan_root.c_str(), ec.message().c_str());
    }
  }
  if (root_exists) {
    try {
      clear_orphan_isolations(root_path, *storage_, [this]() {
        return journal_owner_id();
      });
    } catch (const std::exception & e) {
      all_charged = false;
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                 "Cannot inspect completed recording removal intents in '%s': %s", root_path.c_str(), e.what());
    }
  }
  if (all_charged && !marker_cleanup_pending) {
    std::lock_guard<std::mutex> lock(mutex_);
    journal_roots_.erase(root_path);
    journal_roots_.erase(fallback_journal_root().string());
    if (journal_roots_.empty()) {
      journal_due_ = Clock::time_point::max();
    }
  } else {
    schedule_journal_retry(root_path);
    schedule_journal_retry(fallback_journal_root().string());
  }
  return all_charged;
}

std::unordered_set<std::string> RetentionWorker::hidden_removals(const std::vector<RosbagFileInfo> & pending) {
  std::unordered_set<std::string> hidden;
  for (const auto & row : pending) {
    const auto & progress = row.removal_progress.empty() ? row.directory_identity : row.removal_progress;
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
    const auto bound_id = progress.rfind("empty:", 0) == 0 ? progress.substr(6) : progress;
    if (isolation_marker_present(parent.fd(), name, bound_id)) {
      return true;
    }
    struct stat entry {};
    if (::fstatat(parent.fd(), name.c_str(), &entry, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISDIR(entry.st_mode)) {
      return false;
    }
    const auto id = directory_id(parent.fd()) + "/" + directory_id(entry, parent.fd(), name.c_str());
    return progress == id || progress == "empty:" + id;
  } catch (const std::exception &) {
    return false;
  }
}

std::optional<bool> RetentionWorker::live_directory_matches(const std::string & path, const std::string & identity) {
  if (identity.empty()) {
    return std::nullopt;
  }
  try {
    const auto root = recording_path(path);
    const StorageDirectory parent(root.parent_path());
    struct stat entry {};
    if (::fstatat(parent.fd(), root.filename().c_str(), &entry, AT_SYMLINK_NOFOLLOW) != 0) {
      if (errno == ENOENT) {
        return false;
      }
      return std::nullopt;
    }
    if (!S_ISDIR(entry.st_mode)) {
      return false;
    }
    return directory_id(parent.fd()) + "/" + directory_id(entry, parent.fd(), root.filename().c_str()) == identity;
  } catch (const std::system_error & e) {
    if (e.code().value() == ENOENT) {
      return false;
    }
    return std::nullopt;
  } catch (const std::exception &) {
    return std::nullopt;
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
  for (const auto & [root, captures] : capture_roots_) {
    (void)root;
    for (const auto & capture : captures) {
      ::close(capture.fd);
    }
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
    if (periodic_ || !retries_.empty() || !journal_roots_.empty()) {
      cv_.wait_until(lock, std::min({periodic_ ? periodic_due_ : Clock::time_point::max(), retry_due_, journal_due_}),
                     ready);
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
    if (Clock::now() >= journal_due_) {
      const std::vector<std::string> roots(journal_roots_.begin(), journal_roots_.end());
      journal_due_ = Clock::now() + std::chrono::minutes(1);
      lock.unlock();
      run_job({"unstored recovery", [this, &roots]() {
                 for (const auto & root : roots) {
                   recover_unstored(root);
                 }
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
  for (auto & retry : retries_) {
    if (retry.recording.path != recording.path) {
      continue;
    }
    if (retry.recording.removal_progress == "empty:" + recording.removal_progress) {
      retry.directory_gone = retry.directory_gone || directory_gone;
      return;
    }
    if (recording.removal_progress == "empty:" + retry.recording.removal_progress) {
      retry.recording = recording;
      retry.directory_gone = retry.directory_gone || directory_gone;
      return;
    }
  }
  const auto same = std::find_if(retries_.begin(), retries_.end(), [&](const Retry & retry) {
    return retry.recording.path == recording.path && retry.recording.removal_progress == recording.removal_progress;
  });
  if (same != retries_.end()) {
    same->directory_gone = same->directory_gone || directory_gone;
    return;
  }
  retries_.push_back({recording, directory_gone});
  if (retries_.size() == 1) {
    retry_due_ = Clock::now() + std::chrono::minutes(1);
    periodic_changed_ = true;
    cv_.notify_one();
  }
}

bool RetentionWorker::has_removal_retry(const std::string & path, const std::string & progress) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & active : active_retries_) {
    if (active.first == path && retry_owns_progress(active.second, progress)) {
      return true;
    }
  }
  return std::any_of(retries_.begin(), retries_.end(), [&](const Retry & retry) {
    return retry.recording.path == path && retry_owns_progress(retry.recording.removal_progress, progress);
  });
}

void RetentionWorker::schedule_journal_retry(const std::string & root) {
  if (mode_ != Mode::kThread) {
    return;
  }
  std::error_code ec;
  const auto absolute_root = std::filesystem::absolute(root, ec);
  if (ec) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot schedule unstored recovery in '%s': %s",
               root.c_str(), ec.message().c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  journal_roots_.insert(absolute_root.string());
  journal_due_ = std::min(journal_due_, Clock::now() + std::chrono::minutes(1));
  periodic_changed_ = true;
  cv_.notify_one();
}

void RetentionWorker::retry_removals() {
  std::lock_guard<std::mutex> batch_lock(retry_batch_mutex_);
  ScopedJournalInventory journal_inventory;
  std::vector<Retry> batch;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    batch.swap(retries_);
    retry_due_ = Clock::time_point::max();
    for (const auto & retry : batch) {
      active_retries_.insert({retry.recording.path, retry.recording.removal_progress});
    }
  }
  if (batch.empty()) {
    return;
  }
  std::unordered_map<std::string, RosbagFileInfo> pending_by_path;
  try {
    for (const auto & row : storage_->get_pending_rosbag_removals()) {
      pending_by_path.emplace(row.file_path, row);
    }
  } catch (const std::exception & e) {
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Could not inspect pending removal batch: %s", e.what());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & retry : batch) {
        active_retries_.erase({retry.recording.path, retry.recording.removal_progress});
      }
    }
    for (const auto & retry : batch) {
      schedule_retry(retry.recording, retry.directory_gone);
    }
    return;
  }
  std::unordered_set<std::string> processed;
  for (const auto & retry : batch) {
    const auto & path = retry.recording.path;
    const auto & progress = retry.recording.removal_progress;
    const auto current = pending_by_path.find(path);
    if (current != pending_by_path.end() && owns_pending_recording(retry.recording, current->second) &&
        processed.insert(path).second) {
      if (retry.directory_gone) {
        // The commit response might have been lost. Never unlink a path twice on a database retry.
        finish_removal(retry.recording);
      } else {
        remove_recording(retry.recording);
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_retries_.erase({path, progress});
    }
  }
}

void RetentionWorker::finish_removal(const core::FreedRecording & recording, bool * storage_failure) {
  if (recording.reason != core::RemovalReason::kStale) {
    try {
      const auto root = recording_path(recording.path);
      const StorageDirectory parent(root.parent_path());
      auto identity = recording.removal_progress;
      if (identity.rfind("empty:", 0) == 0) {
        identity.erase(0, 6);
      } else if (identity.rfind("missing:", 0) == 0) {
        identity.erase(0, 8);
      }
      // An absent name on a different mounted volume says nothing about the
      // original directory. Hold this parent descriptor for the marker check.
      if (identity.rfind(directory_id(parent.fd()) + "/", 0) != 0) {
        throw std::runtime_error("recording storage directory changed before removal finalization");
      }
      if (recording.reason == core::RemovalReason::kRetry) {
        // A pre-upgrade basename can be valid while its suffixed journal name
        // is impossible on this filesystem. No such marker can exist.
        const bool adjacent_possible = adjacent_journal_possible(parent.fd(), root.filename().string());
        std::string owner;
        try {
          owner = journal_owner_id();
        } catch (...) {
          if (storage_failure) {
            *storage_failure = true;
          }
          throw;
        }
        if (charged_journal_evidence(recording.path, identity, owner, adjacent_possible, parent.fd()).present) {
          // The pending row is the only durable charge for an adjacent,
          // fallback or isolated journal. Keep it until marker cleanup. The
          // configured storage root may have moved since this row was stored,
          // so retry the marker's own parent rather than only the new root.
          schedule_journal_retry(root.parent_path().string());
          schedule_retry(recording, true);
          return;
        }
      }
      try {
        storage_->finish_rosbag_removal(recording.path, recording.removal_progress);
      } catch (...) {
        if (storage_failure) {
          *storage_failure = true;
        }
        throw;
      }
      try {
        clear_completed_isolation(parent.fd(), root.filename().string(), identity, journal_owner_id());
      } catch (const std::exception & e) {
        core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                   "Could not clear completed removal intent for '%s': %s", recording.path.c_str(), e.what());
      }
    } catch (const std::exception & e) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Failed to finalize removal of '%s': %s",
                 recording.path.c_str(), e.what());
      try {
        const auto pending = storage_->get_pending_rosbag_removal(recording.path);
        auto identity = recording.removal_progress;
        if (identity.rfind("empty:", 0) == 0) {
          identity.erase(0, 6);
        } else if (identity.rfind("missing:", 0) == 0) {
          identity.erase(0, 8);
        }
        if (!pending || !pending_matches_identity(*pending, identity)) {
          const auto root = recording_path(recording.path);
          const StorageDirectory parent(root.parent_path());
          clear_completed_isolation(parent.fd(), root.filename().string(), identity, journal_owner_id());
        }
      } catch (const std::exception & readback_error) {
        core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                   "Could not reconcile completed removal intent for '%s': %s", recording.path.c_str(),
                   readback_error.what());
      }
      schedule_retry(recording, true);
    }
  }
}

bool RetentionWorker::remove_recording(const core::FreedRecording & recording, bool log_success,
                                       bool * storage_failure) {
  return remove_recording_locked(recording, log_success, storage_failure, false);
}

bool RetentionWorker::remove_recording_locked(const core::FreedRecording & recording, bool log_success,
                                              bool * storage_failure, bool journal_owned) {
  if (storage_failure) {
    *storage_failure = false;
  }
  // Stale rows were removed only after the directory was found missing. A new
  // recording may have appeared at that path while this worker job was queued.
  if (recording.reason == core::RemovalReason::kStale) {
    forget_directory(recording.path);
    return true;
  }
  const bool pending = recording.reason != core::RemovalReason::kStale;
  // Journal publication and recovery use this order. A recovery pass can call
  // remove_recording with kRetry while it already owns journal_mutex_.
  std::unique_lock<std::mutex> journal_lock(journal_mutex_, std::defer_lock);
  if (pending && !journal_owned) {
    journal_lock.lock();
  }
  // Keep the pending-phase read, directory traversal, and final handoff in one
  // isolation interval. A second worker may otherwise read an old phase while
  // the first traverses, then downgrade it after the first advances to empty.
  std::unique_lock<std::mutex> isolation_lock(isolation_mutex_, std::defer_lock);
  if (pending) {
    isolation_lock.lock();
  }
  auto current = recording;
  std::optional<RosbagFileInfo> pending_row;
  struct HeldJournalFd {
    int fd{-1};
    ~HeldJournalFd() {
      if (fd >= 0) {
        ::close(fd);
      }
    }
  } journal_fd;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending && current.reason == core::RemovalReason::kRetry) {
      const auto advanced = "empty:" + current.removal_progress;
      const auto queued = std::find_if(retries_.begin(), retries_.end(), [&](const Retry & retry) {
        return retry.recording.path == recording.path && retry.recording.removal_progress == advanced;
      });
      if (queued != retries_.end() || active_retries_.count({recording.path, advanced}) != 0) {
        current.removal_progress = advanced;
      }
    }
    if (current.removal_progress.empty() && current.reason != core::RemovalReason::kRetry) {
      auto known = live_directories_.extract(recording.path);
      if (!known.empty()) {
        current.removal_progress = std::move(known.mapped());
      }
    }
  }
  if (pending) {
    try {
      const auto saved = storage_->get_pending_rosbag_removal(recording.path);
      if (!saved) {
        return false;  // A stale job cannot remove a new directory at the same path.
      }
      if (!owns_pending_recording(recording, *saved)) {
        return false;
      }
      pending_row = *saved;
      if (saved->removal_progress.empty() && !saved->directory_identity.empty() &&
          current.removal_progress != "empty:" + saved->directory_identity) {
        current.removal_progress = saved->directory_identity;
      }
      if (current.reason == core::RemovalReason::kRetry) {
        if (!retry_owns_progress(current.removal_progress, saved->removal_progress)) {
          return false;
        }
      } else if (!saved->removal_progress.empty()) {
        // The database committed this identity with the pending transition.
        // A later capture may have replaced the worker's in-memory path cache.
        // A failed write of a later phase leaves the earlier phase in the
        // database. Keep the worker's more advanced phase on that same parent:
        // downgrading empty to a directory identity would recurse into files
        // created after the first traversal.
        if (current.removal_progress != "empty:" + saved->removal_progress) {
          current.removal_progress = saved->removal_progress;
        }
      }
    } catch (const std::exception & e) {
      if (storage_failure) {
        *storage_failure = true;
      }
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Could not inspect pending removal '%s': %s",
                 recording.path.c_str(), e.what());
      schedule_retry(current, false);
      return false;
    }
  }
  // An uncertain metadata commit may enqueue a retry before any traversal.
  // An empty durable phase proves that no recursive pass could have begun:
  // the first phase write precedes traversal. Publish its journal now. A
  // nonempty phase without a journal is ambiguous and must fail closed.
  const bool fresh_bound_retry =
      pending && !journal_owned && recording.reason == core::RemovalReason::kRetry && pending_row &&
      (recording.fresh_pending || pending_row->removal_progress.empty()) && !current.removal_progress.empty() &&
      current.removal_progress.rfind("missing:", 0) != 0 && current.removal_progress.rfind("empty:", 0) != 0;
  if (pending && (recording.reason != core::RemovalReason::kRetry || fresh_bound_retry)) {
    try {
      journal_owner_id();
    } catch (const std::exception & e) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                 "Cannot prepare journal owner for pending removal '%s': %s", recording.path.c_str(), e.what());
      if (storage_failure) {
        *storage_failure = true;
      }
      if (current.removal_progress.empty()) {
        current.reason = core::RemovalReason::kRetry;
      }
      schedule_retry(current, false);
      return false;
    }
    // The pending row is already charged, but its original identity alone
    // cannot tell a new process whether recursion finished before a rejected
    // empty-phase write. Publish a charged journal before touching children.
    if (current.removal_progress.empty()) {
      if (remember_directory(recording.path)) {
        current.removal_progress = remembered_directory_id(recording.path).value_or("");
      } else {
        // A missing unbound directory has no identity to journal. Persist its
        // terminal missing phase without traversing if the name reappears.
        try {
          const auto root = recording_path(recording.path);
          const StorageDirectory parent(root.parent_path());
          if (persist_missing_if_absent(*storage_, current, parent.fd(), root.filename().string())) {
            current.reason = core::RemovalReason::kRetry;
            schedule_retry(current, false);
            return false;
          }
        } catch (const std::exception & e) {
          core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot mark missing pending recording '%s': %s",
                     recording.path.c_str(), e.what());
          current.reason = core::RemovalReason::kRetry;
          schedule_retry(current, false);
          return false;
        }
      }
    }
    bool already_journaled = false;
    if (fresh_bound_retry) {
      try {
        const auto root = recording_path(recording.path);
        const StorageDirectory parent(root.parent_path());
        already_journaled =
            charged_journal_evidence(recording.path, current.removal_progress, journal_owner_id(),
                                     adjacent_journal_possible(parent.fd(), root.filename().string()), parent.fd())
                .present;
      } catch (const std::exception & e) {
        core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot verify pending journal '%s': %s",
                   recording.path.c_str(), e.what());
        schedule_retry(current, false);
        return false;
      }
    }
    if (current.removal_progress.empty() || !pending_row ||
        (!already_journaled && !journal_unstored_locked(*pending_row, journal_fd.fd, current.removal_progress))) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
                 "Cannot journal pending removal '%s'; its directory stays charged", recording.path.c_str());
      if (current.removal_progress.empty() || current.removal_progress.rfind("missing:", 0) == 0) {
        current.reason = core::RemovalReason::kRetry;
      }
      schedule_retry(current, false);
      return false;
    }
    current.reason = core::RemovalReason::kRetry;
    current.fresh_pending = false;
  }
  bool removed = false;
  try {
    if (pending) {
      std::string owner;
      try {
        owner = journal_owner_id();
      } catch (const std::exception & e) {
        throw RemovalStorageFailure(e.what());
      }
      removed = remove_pending(*storage_, current, owner);
    }
  } catch (const std::exception & e) {
    if (storage_failure && dynamic_cast<const RemovalStorageFailure *>(&e) != nullptr) {
      *storage_failure = true;
    }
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
  if (pending && !removed) {
    // A vanished public name is not proof that its bound directory was
    // deleted. Keep the pending charge, and retry once the original returns.
    core::logf(log_sink_, core::LogLevel::kWarn, logger_name_,
               "Recording '%s' remains charged: directory is missing and removal cannot be confirmed (%s)",
               recording.path.c_str(), removal_reason_name(recording.reason));
    if (!current.removal_progress.empty() && current.removal_progress.rfind("missing:", 0) != 0) {
      schedule_retry(current, false);
    }
    return false;
  }
  if (pending && removed && !journal_owned) {
    if (journal_fd.fd >= 0) {
      ::close(journal_fd.fd);
      journal_fd.fd = -1;
    }
    const auto identity = current.removal_progress.rfind("empty:", 0) == 0 ? current.removal_progress.substr(6)
                                                                           : current.removal_progress;
    try {
      remove_unstored_journal(current.path, identity, journal_owner_id(), {});
    } catch (const std::exception & e) {
      core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Cannot clear completed removal journal '%s': %s",
                 current.path.c_str(), e.what());
      schedule_journal_retry(recording_path(current.path).parent_path().string());
    }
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
  if (isolation_lock.owns_lock()) {
    isolation_lock.unlock();
  }
  if (pending) {
    finish_removal(current, storage_failure);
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
    ScopedJournalInventory journal_inventory;
    std::unordered_map<std::string, RosbagFileInfo> pending_rows;
    const bool checks_pending = std::any_of(recordings.begin(), recordings.end(), [](const auto & recording) {
      return recording.reason == core::RemovalReason::kRetry;
    });
    bool pending_read = !checks_pending;
    if (checks_pending) {
      try {
        for (const auto & row : storage_->get_pending_rosbag_removals()) {
          pending_rows.emplace(row.file_path, row);
        }
        pending_read = true;
      } catch (const std::exception & e) {
        core::logf(log_sink_, core::LogLevel::kWarn, logger_name_, "Could not inspect posted removal batch: %s",
                   e.what());
      }
    }
    for (const auto & recording : recordings) {
      if (recording.reason == core::RemovalReason::kRetry) {
        if (!pending_read) {
          schedule_retry(recording, false);
          continue;
        }
        const auto current = pending_rows.find(recording.path);
        if (current == pending_rows.end() || !owns_pending_recording(recording, current->second) ||
            has_removal_retry(recording.path, recording.removal_progress)) {
          continue;
        }
      }
      remove_recording(recording);
    }
  });
}

}  // namespace ros2_medkit_fault_manager
