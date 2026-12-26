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

#include "ros2_medkit_fault_manager/correlation/correlation_engine.hpp"

#include <algorithm>
#include <sstream>

namespace ros2_medkit_fault_manager {
namespace correlation {

CorrelationEngine::CorrelationEngine(const CorrelationConfig & config)
  : config_(config), matcher_(std::make_unique<PatternMatcher>(config.patterns)) {
}

ProcessFaultResult CorrelationEngine::process_fault(const FaultId & id, const std::string & severity,
                                                    std::chrono::steady_clock::time_point timestamp) {
  std::lock_guard<std::mutex> lock(mutex_);

  // Rules match on the CODE, whoever owns the record. Relations formed below hold exact records.
  const std::string & fault_code = id.fault_code;
  ProcessFaultResult result;

  // Drop the root causes whose window ended before this fault occurred.
  pending_root_causes_.erase(
      std::remove_if(pending_root_causes_.begin(), pending_root_causes_.end(),
                     [timestamp](const PendingRootCause & prc) {
                       auto elapsed =
                           std::chrono::duration_cast<std::chrono::milliseconds>(timestamp - prc.timestamp).count();
                       return elapsed > static_cast<int64_t>(prc.window_ms);
                     }),
      pending_root_causes_.end());

  // Check if this record is a symptom of an existing root cause
  auto symptom_result = try_as_symptom(id, timestamp);
  if (symptom_result) {
    return *symptom_result;
  }

  // Check if this fault is a root cause
  auto root_cause_rule = try_as_root_cause(fault_code);
  if (root_cause_rule) {
    result.is_root_cause = true;
    result.rule_id = *root_cause_rule;

    // Find the rule to get window_ms
    for (const auto & rule : config_.rules) {
      if (rule.id == *root_cause_rule) {
        // Add to pending root causes
        PendingRootCause prc;
        prc.fault_id = id;
        prc.rule_id = rule.id;
        prc.timestamp = timestamp;
        prc.window_ms = rule.window_ms;
        pending_root_causes_.push_back(prc);

        // A root that is already active keeps the symptoms it muted: a re-report only renews its window.
        root_to_symptoms_.try_emplace(id);
        break;
      }
    }

    return result;
  }

  // Check if this record matches an auto-cluster rule
  auto cluster_result = try_auto_cluster(id, severity, timestamp);
  if (cluster_result) {
    return *cluster_result;
  }

  // No correlation found
  return result;
}

ProcessClearResult CorrelationEngine::process_clear(const FaultId & id) {
  std::lock_guard<std::mutex> lock(mutex_);

  ProcessClearResult result;

  // Check if this record is a root cause with symptoms. The lookup is by record, so the
  // cascade reaches exactly the records this root cause muted.
  auto it = root_to_symptoms_.find(id);
  if (it != root_to_symptoms_.end()) {
    // Each relation's own rule decides whether its symptom clears with this root. Another rule
    // that lists the same root code has no say over a relation it did not make.
    for (const auto & symptom_id : it->second) {
      const auto rel = relations_.find({id, symptom_id});
      const CorrelationRule * rule = rel != relations_.end() ? find_rule(rel->second.rule_id) : nullptr;
      if (rule != nullptr && rule->auto_clear_with_root) {
        result.auto_cleared_symptoms.push_back(symptom_id);
      }
    }

    // The symptoms stay muted while another root cause or an active cluster still mutes them
    const std::vector<FaultId> released = it->second;
    root_to_symptoms_.erase(it);
    // A symptom another root record still holds is neither cleared nor unmuted.
    auto & cleared = result.auto_cleared_symptoms;
    cleared.erase(std::remove_if(cleared.begin(), cleared.end(),
                                 [this](const FaultId & symptom_id) {
                                   return std::any_of(root_to_symptoms_.begin(), root_to_symptoms_.end(),
                                                      [&symptom_id](const auto & entry) {
                                                        return std::find(entry.second.begin(), entry.second.end(),
                                                                         symptom_id) != entry.second.end();
                                                      });
                                 }),
                  cleared.end());
    for (auto rel_it = relations_.begin(); rel_it != relations_.end();) {
      rel_it = rel_it->first.first == id ? relations_.erase(rel_it) : std::next(rel_it);
    }
    for (const auto & symptom_id : released) {
      reconcile_muting(symptom_id);
    }
  }

  // Remove from pending root causes
  pending_root_causes_.erase(std::remove_if(pending_root_causes_.begin(), pending_root_causes_.end(),
                                            [&id](const PendingRootCause & prc) {
                                              return prc.fault_id == id;
                                            }),
                             pending_root_causes_.end());

  // Check if this record is part of a cluster
  auto cluster_it = fault_to_cluster_.find(id);
  if (cluster_it != fault_to_cluster_.end()) {
    const std::string cluster_id = cluster_it->second;

    // Clean up pending_clusters_ when fault is cleared before min_count (#127)
    for (auto pending_it = pending_clusters_.begin(); pending_it != pending_clusters_.end();) {
      auto & pending_cluster = pending_it->second.data;
      if (pending_cluster.cluster_id != cluster_id) {
        ++pending_it;
        continue;
      }

      auto & members = pending_cluster.members;
      members.erase(std::remove(members.begin(), members.end(), id), members.end());
      pending_it->second.fault_severities.erase(id);

      if (members.empty()) {
        pending_it = pending_clusters_.erase(pending_it);
        continue;
      }

      // Reassign representative if the cleared record was the representative
      if (pending_cluster.representative == id) {
        reassign_representative(pending_cluster, pending_it->second.fault_severities);
      }

      ++pending_it;
    }

    // Remove record from active cluster
    auto active_it = active_clusters_.find(cluster_id);
    if (active_it != active_clusters_.end()) {
      auto & active_cluster = active_it->second;
      auto & members = active_cluster.members;
      members.erase(std::remove(members.begin(), members.end(), id), members.end());
      auto & active_sevs = active_cluster_severities_[cluster_id];
      active_sevs.erase(id);

      if (members.empty()) {
        active_clusters_.erase(active_it);
        active_cluster_severities_.erase(cluster_id);
      } else if (active_cluster.representative == id) {
        reassign_representative(active_cluster, active_sevs);
        sync_cluster_muting(active_cluster);
      }
    }

    fault_to_cluster_.erase(cluster_it);
  }

  // Remove from muted records if it was a symptom
  muted_faults_.erase(id);
  forget_symptom(id);

  return result;
}

void CorrelationEngine::sync_cluster_muting(const Cluster & cluster) {
  for (const auto & rule : config_.rules) {
    if (rule.id == cluster.rule_id && rule.show_as_single) {
      for (const auto & member : cluster.members) {
        reconcile_muting(member);
      }
      return;
    }
  }
}

bool CorrelationEngine::matches_symptom(const CorrelationRule & rule, const std::string & fault_code) const {
  for (const auto & pattern_id : rule.symptom_pattern_ids) {
    if (matcher_->matches(fault_code, pattern_id)) {
      return true;
    }
  }
  return !rule.inline_symptom_codes.empty() && matcher_->matches_any(fault_code, rule.inline_symptom_codes);
}

const CorrelationRule * CorrelationEngine::find_rule(const std::string & rule_id) const {
  for (const auto & rule : config_.rules) {
    if (rule.id == rule_id) {
      return &rule;
    }
  }
  return nullptr;
}

const std::pair<const std::pair<FaultId, FaultId>, CorrelationEngine::Relation> *
CorrelationEngine::primary_relation(const FaultId & symptom) const {
  const std::pair<const std::pair<FaultId, FaultId>, Relation> * best = nullptr;
  bool best_mutes = false;
  for (const auto & entry : relations_) {
    if (entry.first.second != symptom) {
      continue;
    }
    const CorrelationRule * rule = find_rule(entry.second.rule_id);
    const bool mutes = rule != nullptr && rule->mute_symptoms;
    if (best == nullptr || (mutes && !best_mutes) || (mutes == best_mutes && entry.second.seq > best->second.seq)) {
      best = &entry;
      best_mutes = mutes;
    }
  }
  return best;
}

// The one writer of a record's muted entry. It reads every relation of the record, so the
// report that made a relation and a later clear of another root agree on the entry.
void CorrelationEngine::reconcile_muting(const FaultId & id) {
  if (const auto * rel = primary_relation(id)) {
    const CorrelationRule * rule = find_rule(rel->second.rule_id);
    if (rule != nullptr && rule->mute_symptoms) {
      MutedFaultData muted;
      muted.fault_code = id.fault_code;
      muted.owner = id.owner;
      muted.root_cause_code = rel->first.first.fault_code;
      muted.root_cause_owner = rel->first.first.owner;
      muted.rule_id = rule->id;
      muted.delay_ms = rel->second.delay_ms;
      muted_faults_[id] = muted;
      return;
    }
  }

  const auto cluster_it = fault_to_cluster_.find(id);
  if (cluster_it != fault_to_cluster_.end()) {
    const auto active_it = active_clusters_.find(cluster_it->second);
    if (active_it != active_clusters_.end() && active_it->second.representative != id) {
      const auto & cluster = active_it->second;
      for (const auto & rule : config_.rules) {
        if (rule.id == cluster.rule_id && rule.show_as_single) {
          MutedFaultData muted;
          muted.fault_code = id.fault_code;
          muted.owner = id.owner;
          muted.root_cause_code = cluster.representative.fault_code;
          muted.root_cause_owner = cluster.representative.owner;
          muted.rule_id = cluster.rule_id;
          muted_faults_[id] = muted;
          return;
        }
      }
    }
  }
  muted_faults_.erase(id);
}

void CorrelationEngine::forget_symptom(const FaultId & id) {
  for (auto rel_it = relations_.begin(); rel_it != relations_.end();) {
    rel_it = rel_it->first.second == id ? relations_.erase(rel_it) : std::next(rel_it);
  }
  for (auto & [root_id, symptoms] : root_to_symptoms_) {
    symptoms.erase(std::remove(symptoms.begin(), symptoms.end(), id), symptoms.end());
  }
}

std::vector<MutedFaultData> CorrelationEngine::get_muted_faults() const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<MutedFaultData> result;
  result.reserve(muted_faults_.size());

  for (const auto & [muted_id, data] : muted_faults_) {
    // Owner taken from the key rather than from the stored copy, so the entry always
    // names the record it is filed under.
    MutedFaultData entry = data;
    entry.owner = muted_id.owner;
    result.push_back(entry);
  }

  return result;
}

uint32_t CorrelationEngine::get_muted_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return static_cast<uint32_t>(muted_faults_.size());
}

bool CorrelationEngine::is_muted(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return muted_faults_.find(id) != muted_faults_.end();
}

std::vector<ClusterData> CorrelationEngine::get_clusters() const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<ClusterData> result;
  result.reserve(active_clusters_.size());

  for (const auto & [cluster_id, cluster] : active_clusters_) {
    result.push_back(to_cluster_data(cluster));
  }

  return result;
}

uint32_t CorrelationEngine::get_cluster_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return static_cast<uint32_t>(active_clusters_.size());
}

void CorrelationEngine::cleanup_expired(std::chrono::steady_clock::time_point now) {
  std::lock_guard<std::mutex> lock(mutex_);

  // Clean up expired pending root causes
  pending_root_causes_.erase(
      std::remove_if(pending_root_causes_.begin(), pending_root_causes_.end(),
                     [now](const PendingRootCause & prc) {
                       auto elapsed =
                           std::chrono::duration_cast<std::chrono::milliseconds>(now - prc.timestamp).count();
                       return elapsed > static_cast<int64_t>(prc.window_ms);
                     }),
      pending_root_causes_.end());

  // Clean up expired pending clusters
  std::vector<std::string> expired_pending;
  for (const auto & [rule_id, pending] : pending_clusters_) {
    // Find rule to get window_ms
    for (const auto & rule : config_.rules) {
      if (rule.id == rule_id) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - pending.steady_first_at).count();
        if (elapsed > static_cast<int64_t>(rule.window_ms)) {
          expired_pending.push_back(rule_id);
        }
        break;
      }
    }
  }

  for (const auto & key : expired_pending) {
    auto it = pending_clusters_.find(key);
    if (it != pending_clusters_.end()) {
      if (active_clusters_.find(it->second.data.cluster_id) == active_clusters_.end()) {
        for (const auto & member : it->second.data.members) {
          fault_to_cluster_.erase(member);
        }
      }
      pending_clusters_.erase(it);
    }
  }
}

std::optional<std::string> CorrelationEngine::try_as_root_cause(const std::string & fault_code) {
  for (const auto & rule : config_.rules) {
    if (rule.mode != CorrelationMode::HIERARCHICAL) {
      continue;
    }

    if (matcher_->matches_any(fault_code, rule.root_cause_codes)) {
      return rule.id;
    }
  }

  return std::nullopt;
}

std::optional<ProcessFaultResult> CorrelationEngine::try_as_symptom(const FaultId & id,
                                                                    std::chrono::steady_clock::time_point timestamp) {
  const std::string & fault_code = id.fault_code;
  // The symptom is tied to every root record still inside its window, so it stays
  // muted until the last of them clears. reconcile_muting() then decides the entry
  // from all relations, and the result reports the same root, rule and delay.
  bool tied = false;
  for (const auto & prc : pending_root_causes_) {
    for (const auto & rule : config_.rules) {
      if (rule.id != prc.rule_id || rule.mode != CorrelationMode::HIERARCHICAL) {
        continue;
      }

      // A symptom pattern can match the rule's own root causes (DRIVE_* and DRIVE_POWER_LOST). They are
      // never symptoms of that rule: a root would mute itself, and two roots could mute each other.
      if (matcher_->matches_any(fault_code, rule.root_cause_codes) || !matches_symptom(rule, fault_code)) {
        continue;
      }

      auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(timestamp - prc.timestamp).count();
      if (elapsed > static_cast<int64_t>(rule.window_ms)) {
        continue;
      }

      auto & symptoms = root_to_symptoms_[prc.fault_id];
      if (std::find(symptoms.begin(), symptoms.end(), id) == symptoms.end()) {
        symptoms.push_back(id);
      }
      // A relation keeps the rule of its first attach. Its delay and place follow the latest
      // attach: pending entries run oldest first, so a root reported again leaves the delay
      // behind its latest report, and the muted entry reads that same value.
      auto [rel_it, inserted] = relations_.try_emplace({prc.fault_id, id});
      if (inserted) {
        rel_it->second.rule_id = rule.id;
      }
      rel_it->second.delay_ms = static_cast<uint32_t>(elapsed);
      rel_it->second.seq = next_relation_seq_++;
      tied = true;
      break;
    }
  }

  std::optional<ProcessFaultResult> result;
  if (!tied) {
    return result;
  }
  reconcile_muting(id);
  const auto * rel = primary_relation(id);
  const CorrelationRule * rule = rel != nullptr ? find_rule(rel->second.rule_id) : nullptr;
  if (rule == nullptr) {
    return result;
  }
  result.emplace();
  result->should_mute = rule->mute_symptoms;
  result->root_cause_code = rel->first.first.fault_code;
  result->rule_id = rule->id;
  result->delay_ms = rel->second.delay_ms;
  return result;
}

std::optional<ProcessFaultResult> CorrelationEngine::try_auto_cluster(const FaultId & id, const std::string & severity,
                                                                      std::chrono::steady_clock::time_point timestamp) {
  const std::string & fault_code = id.fault_code;
  for (const auto & rule : config_.rules) {
    if (rule.mode != CorrelationMode::AUTO_CLUSTER) {
      continue;
    }

    // Check if fault matches any pattern
    bool matches = false;
    for (const auto & pattern_id : rule.match_pattern_ids) {
      if (matcher_->matches(fault_code, pattern_id)) {
        matches = true;
        break;
      }
    }

    if (!matches) {
      continue;
    }

    auto now_system = std::chrono::system_clock::now();

    // One pending cluster per rule: records of any owner that match the rule inside the
    // window count towards min_count.
    auto pending_it = pending_clusters_.find(rule.id);
    if (pending_it != pending_clusters_.end()) {
      // Check if within time window using steady_clock timestamp
      auto elapsed =
          std::chrono::duration_cast<std::chrono::milliseconds>(timestamp - pending_it->second.steady_first_at).count();

      if (elapsed > static_cast<int64_t>(rule.window_ms)) {
        // Window expired, start new cluster
        if (active_clusters_.find(pending_it->second.data.cluster_id) == active_clusters_.end()) {
          for (const auto & old_member : pending_it->second.data.members) {
            fault_to_cluster_.erase(old_member);
          }
        }
        pending_clusters_.erase(pending_it);
        pending_it = pending_clusters_.end();
      }
    }

    // Keep faults that already belong to an active cluster for this rule in that cluster
    auto existing_cluster_it = fault_to_cluster_.find(id);
    if (existing_cluster_it != fault_to_cluster_.end()) {
      auto active_it = active_clusters_.find(existing_cluster_it->second);
      if (active_it != active_clusters_.end() && active_it->second.rule_id == rule.id) {
        auto & active_cluster = active_it->second;
        active_cluster.last_at = now_system;
        update_member_severity(rule, active_cluster, active_cluster_severities_[active_cluster.cluster_id], id,
                               severity);
        sync_cluster_muting(active_cluster);
        if (pending_it != pending_clusters_.end() && pending_it->second.data.cluster_id == active_cluster.cluster_id) {
          pending_it->second.data.last_at = now_system;
          update_member_severity(rule, pending_it->second.data, pending_it->second.fault_severities, id, severity);
        }
        ProcessFaultResult result;
        result.cluster_id = active_cluster.cluster_id;
        if (rule.show_as_single && id != active_cluster.representative) {
          result.should_mute = true;
        }
        return result;
      }
    }

    if (pending_it == pending_clusters_.end()) {
      // Start new pending cluster
      PendingCluster pending;
      pending.steady_first_at = timestamp;
      pending.data.cluster_id = generate_cluster_id(rule.id);
      pending.data.rule_id = rule.id;
      pending.data.rule_name = rule.name;
      pending.data.label = rule.name;  // Use rule name as label
      pending.data.representative = id;
      pending.data.representative_severity = severity;
      pending.data.members.push_back(id);
      pending.fault_severities[id] = severity;
      pending.data.first_at = now_system;
      pending.data.last_at = now_system;

      pending_clusters_[rule.id] = pending;
      fault_to_cluster_[id] = pending.data.cluster_id;

      // Not enough faults yet for a cluster
      ProcessFaultResult result;
      result.cluster_id = pending.data.cluster_id;
      // Don't mute - first fault is the representative
      return result;
    }

    // Add to existing pending cluster
    auto & pending = pending_it->second;
    auto & cluster = pending.data;

    // Check for duplicate
    if (std::find(cluster.members.begin(), cluster.members.end(), id) != cluster.members.end()) {
      // Already in cluster - ensure consistent muting for duplicates
      update_member_severity(rule, cluster, pending.fault_severities, id, severity);
      ProcessFaultResult result;
      result.cluster_id = cluster.cluster_id;
      if (rule.show_as_single && id != cluster.representative && cluster.members.size() >= rule.min_count) {
        result.should_mute = true;
      }
      return result;
    }

    cluster.members.push_back(id);
    pending.fault_severities[id] = severity;
    cluster.last_at = now_system;
    fault_to_cluster_[id] = cluster.cluster_id;

    // Update representative based on rule's representative selection
    bool update_representative = false;
    switch (rule.representative) {
      case Representative::FIRST:
        // Keep first fault as representative
        break;
      case Representative::MOST_RECENT:
        update_representative = true;
        break;
      case Representative::HIGHEST_SEVERITY:
        if (severity_rank(severity) > severity_rank(cluster.representative_severity)) {
          update_representative = true;
        }
        break;
    }

    if (update_representative) {
      cluster.representative = id;
      cluster.representative_severity = severity;
    }

    ProcessFaultResult result;
    result.cluster_id = cluster.cluster_id;

    // Sync active cluster if already active or if threshold reached for the first time
    bool already_active = (active_clusters_.find(cluster.cluster_id) != active_clusters_.end());
    if (already_active || cluster.members.size() >= rule.min_count) {
      active_clusters_[cluster.cluster_id] = cluster;
      active_cluster_severities_[cluster.cluster_id] = pending.fault_severities;
      sync_cluster_muting(active_clusters_[cluster.cluster_id]);

      // Retroactively mute all non-representative faults added before threshold
      if (!already_active && rule.show_as_single) {
        for (const auto & member : cluster.members) {
          if (member != cluster.representative && member != id) {
            result.retroactive_mute_ids.push_back(member);
          }
        }
      }

      // Mute non-representative faults
      if (rule.show_as_single && id != cluster.representative) {
        result.should_mute = true;
      }
    }

    return result;
  }

  return std::nullopt;
}

std::string CorrelationEngine::generate_cluster_id(const std::string & rule_id) {
  ++cluster_counter_;
  std::ostringstream oss;
  oss << rule_id << "_" << cluster_counter_;
  return oss.str();
}

ClusterData CorrelationEngine::to_cluster_data(const Cluster & cluster) {
  ClusterData data;
  data.cluster_id = cluster.cluster_id;
  data.rule_id = cluster.rule_id;
  data.rule_name = cluster.rule_name;
  data.label = cluster.label;
  data.representative_code = cluster.representative.fault_code;
  data.representative_owner = cluster.representative.owner;
  data.representative_severity = cluster.representative_severity;
  data.fault_codes.reserve(cluster.members.size());
  data.fault_owners.reserve(cluster.members.size());
  for (const auto & member : cluster.members) {
    data.fault_codes.push_back(member.fault_code);
    data.fault_owners.push_back(member.owner);
  }
  data.first_at = cluster.first_at;
  data.last_at = cluster.last_at;
  return data;
}

void CorrelationEngine::update_member_severity(const CorrelationRule & rule, Cluster & cluster,
                                               std::map<FaultId, std::string> & severities, const FaultId & id,
                                               const std::string & severity) const {
  severities[id] = severity;
  if (rule.representative != Representative::HIGHEST_SEVERITY) {
    return;
  }
  if (cluster.representative == id) {
    // A downgraded representative may no longer be the highest
    reassign_representative(cluster, severities);
  } else if (severity_rank(severity) > severity_rank(cluster.representative_severity)) {
    cluster.representative = id;
    cluster.representative_severity = severity;
  }
}

void CorrelationEngine::reassign_representative(Cluster & cluster,
                                                const std::map<FaultId, std::string> & severities) const {
  const auto & members = cluster.members;
  if (members.empty()) {
    return;
  }

  const auto severity_of = [&severities](const FaultId & member) {
    auto sev_it = severities.find(member);
    return sev_it != severities.end() ? sev_it->second : std::string();
  };

  for (const auto & rule : config_.rules) {
    if (rule.id != cluster.rule_id) {
      continue;
    }

    switch (rule.representative) {
      case Representative::FIRST: {
        cluster.representative = members.front();
        cluster.representative_severity = severity_of(members.front());
        break;
      }
      case Representative::HIGHEST_SEVERITY: {
        FaultId best = members.front();
        int best_rank = -1;
        for (const auto & member : members) {
          auto sev_it = severities.find(member);
          int rank = (sev_it != severities.end()) ? severity_rank(sev_it->second) : 0;
          if (rank > best_rank) {
            best_rank = rank;
            best = member;
          }
        }
        cluster.representative = best;
        cluster.representative_severity = severity_of(best);
        break;
      }
      case Representative::MOST_RECENT: {
        cluster.representative = members.back();
        cluster.representative_severity = severity_of(members.back());
        break;
      }
    }
    break;
  }
}

}  // namespace correlation
}  // namespace ros2_medkit_fault_manager
