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

#pragma once

#include <map>
#include <mutex>
#include <set>
#include <string>
#include <utility>

namespace ros2_medkit_fault_manager::core {

/// Which per-source records of a code share one snapshot capture.
///
/// A capture is shared while it is queued or running: a record of the same code that confirms in
/// that time is written from the same sample, because the sample is taken after its confirmation.
/// Once the capture has been written for every member the group is gone, so a record confirming
/// later gets a capture of its own and never an older sample. Thread-safe; no storage or ROS calls,
/// so the caller may hold it on the report path.
class CaptureGroups {
 public:
  /// What the caller does with the capture job of a confirmed record.
  enum class Admission {
    kEnqueue,  ///< Queue a capture job for the record.
    kJoined    ///< The record joined a queued or running capture: queue nothing.
  };

  /// What a capture job does when it starts.
  enum class Start {
    kAlone,   ///< Sample and write for this record only.
    kSample,  ///< Sample, then write for every member (take_unwritten() until it is empty).
    kShared   ///< Another job samples for this record: do nothing.
  };

  /// Called on confirmation, before a job is queued. The first record of a code opens a queued
  /// group and is its primary. A record confirming while the group is queued joins it. A new
  /// record confirming while it runs joins it too: it is written from the sample being taken. A
  /// member confirming again while the group runs leaves it and gets a job of its own, sampled after
  /// the new confirmation: the running sample is not this occurrence's.
  Admission admit(const std::string & code, const std::string & owner);

  /// Called when the job of @p owner starts. A record admitted for a job of its own runs alone; the
  /// first job of a queued group (or of a code with no group) samples for the group; a job whose
  /// record is already a member of a running group has nothing to do.
  Start start(const std::string & code, const std::string & owner);

  /// The members of @p code the sampling job of @p sampler has not written yet (not in
  /// @p written). When none is left the group is closed and an empty set is returned. If the group
  /// is gone, only @p sampler is returned (when not written yet).
  std::set<std::string> take_unwritten(const std::string & code, const std::string & sampler,
                                       const std::set<std::string> & written);

  /// The queued job of @p owner did not run. If it was the job of a group that has not started,
  /// the group goes: its capture is lost for every member, and a later confirmation opens a new one.
  /// @return The other members of the group that went (empty when no group went).
  std::set<std::string> withdraw(const std::string & code, const std::string & owner);

  /// The sampling job of @p code failed: the group goes, so no member waits for it.
  void drop(const std::string & code);

  /// Whether the running capture of @p code still writes for @p owner. A member that confirmed
  /// again since it joined has left: its record must not get the sample. Checked before each write.
  bool still_member(const std::string & code, const std::string & owner) const;

  /// Whether @p code has an open group. For tests.
  bool has_group(const std::string & code) const;

 private:
  struct Group {
    bool running{false};
    std::string primary;           ///< Owner whose job was queued for the group
    std::set<std::string> owners;  ///< Records the capture is written for
    /// Members that confirmed again while the group ran. The running sample is older than their
    /// current occurrence, so a later confirmation of theirs never joins this run either.
    std::set<std::string> left;
  };

  mutable std::mutex mutex_;
  std::map<std::string, Group> groups_;
  /// (code, owner) of each queued job that samples for its record alone: a member that confirmed
  /// again while its group ran. Kept apart from the groups, which may close before such a job starts.
  std::multiset<std::pair<std::string, std::string>> solo_;
};

}  // namespace ros2_medkit_fault_manager::core
