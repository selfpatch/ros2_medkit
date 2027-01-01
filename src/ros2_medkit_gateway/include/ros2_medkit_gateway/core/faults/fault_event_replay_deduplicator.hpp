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

#include <array>
#include <cstddef>
#include <cstdint>
#include <list>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"

namespace ros2_medkit_gateway {

/// Deduplicates DDS transient_local history replays delivered when a reader
/// rematches an existing writer (for example after a DDS participant lease
/// expiry). Not thread-safe: callers must synchronize access externally.
class FaultEventReplayDeduplicator {
 public:
  /// Bounded fallback window size (larger than the writer's history depth of 100).
  static constexpr size_t kDefaultWindowSize = 256;
  /// Maximum storage size of a ROS 2 publisher GID (24 on Humble, 16 on Jazzy+;
  /// shorter GIDs are zero-padded).
  static constexpr size_t kGidSize = 24;
  /// Maximum number of publisher GIDs tracked in publication-sequence mode.
  static constexpr size_t kMaxTrackedGids = 64;

  using PublisherGid = std::array<uint8_t, kGidSize>;

  explicit FaultEventReplayDeduplicator(size_t max_entries = kDefaultWindowSize, size_t max_gids = kMaxTrackedGids);
  ~FaultEventReplayDeduplicator() = default;

  FaultEventReplayDeduplicator(const FaultEventReplayDeduplicator &) = delete;
  FaultEventReplayDeduplicator & operator=(const FaultEventReplayDeduplicator &) = delete;
  FaultEventReplayDeduplicator(FaultEventReplayDeduplicator &&) = delete;
  FaultEventReplayDeduplicator & operator=(FaultEventReplayDeduplicator &&) = delete;

  /// Returns true if this delivery is a replay of an already-seen event.
  /// Otherwise records it and returns false.
  ///
  /// When @p has_pub_seq is true and @p publisher_gid is non-zero, deduplicates
  /// by monotonic per-publisher publication sequence number. Otherwise (e.g.
  /// Humble CycloneDDS, which leaves publication_sequence_number unsupported and
  /// rotates publisher_gid across lease-expiry rematches, or an all-zero GID),
  /// deduplicates by exact membership on (source_timestamp_ns, canonical
  /// FaultEventRecord) without publisher_gid, failing open when
  /// source_timestamp_ns <= 0.
  bool is_duplicate_and_record(const PublisherGid & publisher_gid, bool has_pub_seq, uint64_t pub_seq,
                               int64_t source_timestamp_ns,
                               const ros2_medkit::fault_detection::FaultEventRecord & event);

 private:
  struct GidHash {
    size_t operator()(const PublisherGid & gid) const noexcept;
  };

  struct FallbackKey {
    int64_t source_timestamp_ns{0};
    std::string event_type;
    int64_t timestamp_ns{0};
    std::vector<std::string> auto_cleared_codes;
    std::string fault_code;
    uint8_t severity{0};
    std::string description;
    int64_t first_occurred_ns{0};
    int64_t last_occurred_ns{0};
    int64_t last_passed_ns{0};
    uint32_t occurrence_count{0};
    std::string status;
    std::vector<std::string> reporting_sources;
    std::string owner;
    int64_t confirmed_at_ns{0};

    bool operator==(const FallbackKey & other) const noexcept;
  };

  struct FallbackKeyPtrHash {
    size_t operator()(const FallbackKey * key) const noexcept;
  };

  struct FallbackKeyPtrEqual {
    bool operator()(const FallbackKey * lhs, const FallbackKey * rhs) const noexcept;
  };

  using GidList = std::list<std::pair<PublisherGid, uint64_t>>;

  size_t max_entries_;
  size_t max_gids_;
  GidList gid_lru_;
  std::unordered_map<PublisherGid, GidList::iterator, GidHash> gid_index_;
  std::list<FallbackKey> fallback_fifo_;
  std::unordered_set<const FallbackKey *, FallbackKeyPtrHash, FallbackKeyPtrEqual> fallback_index_;
};

}  // namespace ros2_medkit_gateway
