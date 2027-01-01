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

#include "ros2_medkit_gateway/core/faults/fault_event_replay_deduplicator.hpp"

#include <algorithm>
#include <functional>
#include <iterator>

namespace ros2_medkit_gateway {

namespace {

void hash_combine(size_t & seed, size_t value) noexcept {
  seed ^= value + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
}

void hash_string_vec(size_t & seed, const std::vector<std::string> & values) noexcept {
  hash_combine(seed, std::hash<size_t>{}(values.size()));
  for (const auto & item : values) {
    hash_combine(seed, std::hash<std::string>{}(item));
  }
}

}  // namespace

FaultEventReplayDeduplicator::FaultEventReplayDeduplicator(size_t max_entries, size_t max_gids)
  : max_entries_(std::max<size_t>(max_entries, 1u)), max_gids_(std::max<size_t>(max_gids, 1u)) {
}

size_t FaultEventReplayDeduplicator::GidHash::operator()(const PublisherGid & gid) const noexcept {
  size_t seed = 0;
  for (const uint8_t byte : gid) {
    hash_combine(seed, std::hash<uint8_t>{}(byte));
  }
  return seed;
}

bool FaultEventReplayDeduplicator::FallbackKey::operator==(const FallbackKey & other) const noexcept {
  return source_timestamp_ns == other.source_timestamp_ns && event_type == other.event_type &&
         timestamp_ns == other.timestamp_ns && auto_cleared_codes == other.auto_cleared_codes &&
         fault_code == other.fault_code && severity == other.severity && description == other.description &&
         first_occurred_ns == other.first_occurred_ns && last_occurred_ns == other.last_occurred_ns &&
         last_passed_ns == other.last_passed_ns && occurrence_count == other.occurrence_count &&
         status == other.status && reporting_sources == other.reporting_sources && owner == other.owner &&
         confirmed_at_ns == other.confirmed_at_ns;
}

size_t FaultEventReplayDeduplicator::FallbackKeyPtrHash::operator()(const FallbackKey * key) const noexcept {
  size_t seed = 0;
  hash_combine(seed, std::hash<int64_t>{}(key->source_timestamp_ns));
  hash_combine(seed, std::hash<std::string>{}(key->event_type));
  hash_combine(seed, std::hash<int64_t>{}(key->timestamp_ns));
  hash_string_vec(seed, key->auto_cleared_codes);
  hash_combine(seed, std::hash<std::string>{}(key->fault_code));
  hash_combine(seed, std::hash<uint8_t>{}(key->severity));
  hash_combine(seed, std::hash<std::string>{}(key->description));
  hash_combine(seed, std::hash<int64_t>{}(key->first_occurred_ns));
  hash_combine(seed, std::hash<int64_t>{}(key->last_occurred_ns));
  hash_combine(seed, std::hash<int64_t>{}(key->last_passed_ns));
  hash_combine(seed, std::hash<uint32_t>{}(key->occurrence_count));
  hash_combine(seed, std::hash<std::string>{}(key->status));
  hash_string_vec(seed, key->reporting_sources);
  hash_combine(seed, std::hash<std::string>{}(key->owner));
  hash_combine(seed, std::hash<int64_t>{}(key->confirmed_at_ns));
  return seed;
}

bool FaultEventReplayDeduplicator::FallbackKeyPtrEqual::operator()(const FallbackKey * lhs,
                                                                   const FallbackKey * rhs) const noexcept {
  return *lhs == *rhs;
}

bool FaultEventReplayDeduplicator::is_duplicate_and_record(
    const PublisherGid & publisher_gid, bool has_pub_seq, uint64_t pub_seq, int64_t source_timestamp_ns,
    const ros2_medkit::fault_detection::FaultEventRecord & event) {
  const bool has_nonzero_gid = std::any_of(publisher_gid.begin(), publisher_gid.end(), [](uint8_t byte) {
    return byte != 0u;
  });
  if (has_pub_seq && has_nonzero_gid) {
    const auto it = gid_index_.find(publisher_gid);
    if (it != gid_index_.end()) {
      gid_lru_.splice(gid_lru_.end(), gid_lru_, it->second);
      if (pub_seq <= it->second->second) {
        return true;
      }
      it->second->second = pub_seq;
      return false;
    }
    gid_lru_.emplace_back(publisher_gid, pub_seq);
    gid_index_.emplace(publisher_gid, std::prev(gid_lru_.end()));
    while (gid_lru_.size() > max_gids_) {
      gid_index_.erase(gid_lru_.front().first);
      gid_lru_.pop_front();
    }
    return false;
  }

  // Fallback for RMWs without publication_sequence_number (e.g. Humble CycloneDDS).
  // Fail open when source_timestamp_ns is unavailable.
  if (source_timestamp_ns <= 0) {
    return false;
  }

  FallbackKey key;
  key.source_timestamp_ns = source_timestamp_ns;
  key.event_type = event.event_type;
  key.timestamp_ns = event.timestamp_ns;
  key.auto_cleared_codes = event.auto_cleared_codes;
  key.fault_code = event.fault.fault_code;
  key.severity = event.fault.severity;
  key.description = event.fault.description;
  key.first_occurred_ns = event.fault.first_occurred_ns;
  key.last_occurred_ns = event.fault.last_occurred_ns;
  key.last_passed_ns = event.fault.last_passed_ns;
  key.occurrence_count = event.fault.occurrence_count;
  key.status = event.fault.status;
  key.reporting_sources = event.fault.reporting_sources;
  key.owner = event.fault.owner;
  key.confirmed_at_ns = event.fault.confirmed_at_ns;

  if (fallback_index_.find(&key) != fallback_index_.end()) {
    return true;
  }

  fallback_fifo_.push_back(std::move(key));
  fallback_index_.insert(&fallback_fifo_.back());
  while (fallback_fifo_.size() > max_entries_) {
    fallback_index_.erase(&fallback_fifo_.front());
    fallback_fifo_.pop_front();
  }
  return false;
}

}  // namespace ros2_medkit_gateway
