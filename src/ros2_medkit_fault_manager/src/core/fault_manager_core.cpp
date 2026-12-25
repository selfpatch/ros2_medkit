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

#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_served_size.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace ros2_medkit_fault_manager::core {

namespace {

bool is_valid_severity(uint8_t severity) {
  return severity <= fd::severity::kCritical;
}

int64_t seconds_to_ns(double seconds) {
  return static_cast<int64_t>(std::llround(seconds * 1.0e9));
}

/// @p base plus @p period_ns, held at INT64_MAX instead of overflowing.
int64_t add_saturating(int64_t base, int64_t period_ns) {
  return base > INT64_MAX - period_ns ? INT64_MAX : base + period_ns;
}

/// A job due at @p due runs from half a period earlier: the callers' timers use the steady clock and
/// @p now is wall time.
bool job_is_due(int64_t now, int64_t due, int64_t period_ns) {
  return now >= due - period_ns / 2;
}

/// The first @p due + k * @p period_ns (k >= 1) that is later than @p now. A late tick keeps the job's
/// phase.
int64_t next_due_ns(int64_t due, int64_t now, int64_t period_ns) {
  if (period_ns <= 0) {
    return now;
  }
  const int64_t k = (now > due ? (now - due) / period_ns : 0) + 1;
  if (k > (INT64_MAX - due) / period_ns) {
    return INT64_MAX;
  }
  return due + k * period_ns;
}

/// Name of a Fault.msg SEVERITY_* value, as the constants spell it.
const char * severity_name(uint8_t severity) {
  switch (severity) {
    case fd::severity::kInfo:
      return "INFO";
    case fd::severity::kWarn:
      return "WARN";
    case fd::severity::kError:
      return "ERROR";
    case fd::severity::kCritical:
      return "CRITICAL";
    default:
      return "UNKNOWN";
  }
}
/// Stores whether a queue holds writes into a flag when it leaves scope, also on a throw.
template <typename Queue>
class QueueFlag {
 public:
  QueueFlag(const Queue & queue, std::atomic<bool> & flag) : queue_(queue), flag_(flag) {
  }
  QueueFlag(const QueueFlag &) = delete;
  QueueFlag & operator=(const QueueFlag &) = delete;
  QueueFlag(QueueFlag &&) = delete;
  QueueFlag & operator=(QueueFlag &&) = delete;
  ~QueueFlag() {
    flag_.store(!queue_.empty(), std::memory_order_release);
  }

 private:
  const Queue & queue_;
  std::atomic<bool> & flag_;
};

std::string extract_topic_name(const std::string & topic_path) {
  auto pos = topic_path.rfind('/');
  if (pos != std::string::npos && pos < topic_path.length() - 1) {
    return topic_path.substr(pos + 1);
  }
  return topic_path;
}

}  // namespace

std::string validate_fault_code(const std::string & fault_code) {
  if (fault_code.empty()) {
    return "fault_code cannot be empty";
  }

  if (fault_code.length() > kMaxFaultCodeLength) {
    return "fault_code exceeds maximum length of " + std::to_string(kMaxFaultCodeLength);
  }

  // Allow only alphanumeric, underscore, hyphen, and dot.
  // This prevents path traversal (../) and header injection (\r\n, ").
  for (char c : fault_code) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_' && c != '-' && c != '.') {
      return "fault_code contains invalid character '" + std::string(1, c) +
             "'. Only alphanumeric, underscore, hyphen, and dot are allowed";
    }
  }

  if (fault_code.find("..") != std::string::npos) {
    return "fault_code cannot contain '..'";
  }

  return "";
}

std::string storage_unavailable(const std::exception & e) {
  return std::string("Fault storage unavailable: ") + e.what();
}

FaultManagerCore::FaultManagerCore(FaultManagerConfig config, CoreParts parts, EventSink & events, CaptureHooks & hooks,
                                   const WallClock & clock, LogSink & log)
  : config_(std::move(config))
  , storage_(std::move(parts.storage))
  , audit_(std::move(parts.audit))
  , correlation_(std::move(parts.correlation))
  , global_debounce_(parts.global_debounce)
  , entity_resolver_(std::move(parts.entity_resolver))
  , fault_code_resolver_(std::move(parts.fault_code_resolver))
  , events_(events)
  , hooks_(hooks)
  , clock_(clock)
  , log_(log)
  , audit_confirmed_only_(config_.audit_log_transitions == "confirmed_only")
  , audit_fail_closed_(config_.audit_log_fail_closed) {
  const int64_t now_ns = clock_.now_ns();
  last_tick_ns_ = now_ns;
  auto_confirm_due_ns_ = add_saturating(now_ns, seconds_to_ns(kAutoConfirmPeriodSec));
  cleanup_due_ns_ = add_saturating(now_ns, seconds_to_ns(config_.correlation_cleanup_interval_sec));
}

ReportOutcome FaultManagerCore::report(const fd::FaultReport & report) {
  ReportOutcome outcome;
  outcome.reject_reason = validate(report);
  if (!outcome.reject_reason.empty()) {
    return outcome;
  }
  try {
    return report_batch({ReceivedReport{report, clock_.now_ns()}}).front();
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, config_.logger_name, "Failed to connect with the fault storage server: %s", e.what());
    return outcome;
  }
}

ClearOutcome FaultManagerCore::clear(const std::string & code, const std::string & source_id,
                                     bool skip_correlation_auto_clear) {
  std::lock_guard<std::mutex> lock(mutex_);
  const QueueFlag flag(queued_writes_, writes_queued_);
  announce_queued_writes_locked();
  // Per code, writes apply in arrival order. Checked before the record is resolved: an unscoped clear picks its
  // record from the status of every record of the code.
  if (queued_write_of_code_locked(code)) {
    const std::string reason =
        "ClearFault of '" + code + "' waits: an earlier write of the code has an unknown commit outcome";
    logf(log_, LogLevel::kDebug, config_.logger_name, "%s", reason.c_str());
    ClearOutcome outcome;
    outcome.message = storage_unavailable(StorageUnavailableError(reason));
    outcome.storage_unavailable = true;
    return outcome;
  }
  return clear_locked(code, source_id, skip_correlation_auto_clear);
}

bool FaultManagerCore::queued_write_of_locked(const FaultId & id) const {
  return std::any_of(queued_writes_.begin(), queued_writes_.end(), [&id](const QueuedWrite & write) {
    if (const auto * report = std::get_if<CommittedReport>(&write)) {
      return report->id == id;
    }
    return std::get<InDoubtClear>(write).id == id;
  });
}

bool FaultManagerCore::queued_write_of_code_locked(const std::string & code) const {
  return std::any_of(queued_writes_.begin(), queued_writes_.end(), [&code](const QueuedWrite & write) {
    if (const auto * report = std::get_if<CommittedReport>(&write)) {
      return report->id.fault_code == code;
    }
    return std::get<InDoubtClear>(write).id.fault_code == code;
  });
}

ListOutcome FaultManagerCore::list(const ListQuery & query) {
  std::lock_guard<std::mutex> lock(mutex_);
  return list_locked(query);
}

FaultDetail FaultManagerCore::get(const std::string & code, const std::string & source_id) {
  std::vector<std::pair<size_t, std::string>> rosbag_paths;
  FaultDetail detail;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    detail = get_locked(code, source_id, rosbag_paths);
  }
  // Reads metadata.yaml per recording; outside the lock so fault reports do not wait on disk.
  for (const auto & [index, path] : rosbag_paths) {
    auto & entry = detail.snapshots[index];
    entry.size_bytes = rosbag_served_bytes(path, entry.size_bytes);
  }
  return detail;
}

std::optional<FaultId> FaultManagerCore::resolve_target(const std::string & fault_code, const std::string & source_id,
                                                        std::string & error) {
  std::lock_guard<std::mutex> lock(mutex_);
  return resolve_target_locked(fault_code, source_id, error);
}

std::optional<FaultId> FaultManagerCore::resolve_target_locked(const std::string & fault_code,
                                                               const std::string & source_id, std::string & error,
                                                               bool * not_found, bool * unavailable) {
  error.clear();

  try {
    if (!source_id.empty()) {
      // The record the id owns, which is how a shared record (owner `*`) is addressed. Otherwise the
      // record this source reports into, so a client that only knows a reporting source reaches the
      // shared record of a default code.
      // An owned record that is CLEARED is history once the code sends this source to another record
      // (per_source was removed): the call then means the record the source reports into, if it exists.
      FaultId id{fault_code, source_id};
      const FaultId routed = record_id_for(fault_code, source_id);
      if (storage_->contains(id)) {
        if (routed == id || !storage_->contains(routed)) {
          return id;
        }
        const auto owned = storage_->get_fault(id);
        if (owned && owned->status != fd::fault_status::kCleared) {
          return id;
        }
      }
      id = routed;
      if (!storage_->contains(id)) {
        error = "Fault not found: " + fault_code + " (source " + source_id + ")";
        if (not_found) {
          *not_found = true;
        }
        return std::nullopt;
      }
      return id;
    }

    // Unscoped. One record: the call means that record. Several: refuse rather than
    // pick, because acting on an arbitrary record is the failure the per-source choice
    // exists to avoid, and the caller cannot tell which one it got.
    const auto candidates = storage_->get_ids_by_code(fault_code);
    if (candidates.empty()) {
      error = "Fault not found: " + fault_code;
      if (not_found) {
        *not_found = true;
      }
      return std::nullopt;
    }
    if (candidates.size() > 1) {
      // A cleared record is history, not a second target: with one active record the call means that one,
      // even when it is left from an earlier configuration of the code (the startup check names those).
      std::vector<FaultId> active;
      for (const auto & candidate : candidates) {
        const auto record = storage_->get_fault(candidate);
        if (record && record->status != fd::fault_status::kCleared) {
          active.push_back(candidate);
        }
      }
      if (active.size() == 1) {
        return active.front();
      }
      // Several active records, or none: a code configured shared means its shared record, if it has one.
      const bool configured_shared = !(fault_code_resolver_ && fault_code_resolver_->per_source(fault_code));
      if (configured_shared) {
        const auto & pool = active.empty() ? candidates : active;
        for (const auto & candidate : pool) {
          if (candidate.owner == kSharedOwner) {
            return candidate;
          }
        }
      }
      const auto & listed = active.empty() ? candidates : active;
      std::string owners;
      for (const auto & candidate : listed) {
        if (!owners.empty()) {
          owners += ", ";
        }
        owners += candidate.owner;
      }
      error = "ambiguous: " + fault_code + " has " + std::to_string(listed.size()) + " records, owned by (" + owners +
              "). Set source_id to pick one.";
      return std::nullopt;
    }
    return candidates.front();
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, config_.logger_name, "Failed to connect with the fault storage server: %s", e.what());
    error = storage_unavailable(e);
    if (unavailable) {
      *unavailable = true;
    }
    return std::nullopt;
  }
}

FaultId FaultManagerCore::record_id_for(const std::string & fault_code, const std::string & source_id) const {
  if (fault_code_resolver_ && fault_code_resolver_->per_source(fault_code)) {
    return FaultId{fault_code, source_id};
  }
  return FaultId{fault_code, kSharedOwner};
}

std::vector<fd::FaultRecord> FaultManagerCore::list_for_entity(const std::string & entity_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<fd::FaultRecord> result;
  for (auto & fault : storage_->get_all_faults()) {
    if (matches_entity(fault.reporting_sources, entity_id)) {
      result.push_back(std::move(fault));
    }
  }
  return result;
}

void FaultManagerCore::record_transition(const char * transition, const fd::FaultRecord & fault, const FaultId & id,
                                         const std::string & source_id, int64_t occurred_at_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  audit_transition(transition, fault, id, source_id, occurred_at_ns);
}

RosbagDeleteResult FaultManagerCore::delete_rosbag(RosbagRetention & retention, const std::string & recording_id,
                                                   const std::vector<std::string> & scope_fault_codes,
                                                   int64_t occurred_at_ns,
                                                   const std::function<bool(const FaultId &)> & has_job) {
  std::lock_guard<std::mutex> lock(mutex_);
  RosbagDeleteResult result;
  const auto refuse = [&result](std::string message) {
    result.result = RosbagDeleteResult::Result::kStorageUnavailable;
    result.message = std::move(message);
  };
  const auto decision = retention.decide_delete(recording_id, scope_fault_codes);
  switch (decision.result) {
    case DeleteDecision::Result::kDelete:
      break;
    case DeleteDecision::Result::kNotFound:
      return result;
    case DeleteDecision::Result::kFaultActive:
      result.result = RosbagDeleteResult::Result::kFaultActive;
      result.fault_codes = decision.fault_codes;
      result.active_fault_codes = decision.active_fault_codes;
      return result;
    case DeleteDecision::Result::kStorageUnavailable:
      refuse("Recording " + recording_id +
             " cannot be deleted now: its rows or faults could not be read, or its storage path is unavailable");
      return result;
  }
  // A write the server may still apply, or one the writer has not answered, can change the status just read.
  const auto undecided =
      std::find_if(decision.fault_ids.begin(), decision.fault_ids.end(), [this, &has_job](const FaultId & id) {
        return queued_write_of_locked(id) || has_job(id);
      });
  if (undecided != decision.fault_ids.end()) {
    refuse("Recording " + recording_id + " cannot be deleted now: a write of its linked fault '" +
           undecided->fault_code + "' (owner " + undecided->owner + ") is not decided yet");
    return result;
  }

  // Written before the rows go: the event records the decision.
  try {
    record_rosbag_deleted_locked(recording_id, decision.fault_ids, occurred_at_ns);
  } catch (const std::exception & e) {
    refuse("The audit log could not record the delete of " + recording_id + ": " + e.what());
    return result;
  }

  auto outcome = retention.delete_recording(decision.rows);
  switch (outcome.result) {
    case DeleteOutcome::Result::kDeleted:
      result.result = RosbagDeleteResult::Result::kDeleted;
      result.fault_codes = decision.fault_codes;
      result.unlink_paths = std::move(outcome.unlink_paths);
      break;
    case DeleteOutcome::Result::kNotFound:
      break;
    case DeleteOutcome::Result::kStorageUnavailable:
      refuse("The rows of recording " + recording_id + " could not be removed");
      break;
    case DeleteOutcome::Result::kInDoubt:
      refuse("Recording " + recording_id + " kept: the commit outcome is unknown for the removal of its rows");
      break;
  }
  return result;
}

void FaultManagerCore::record_rosbag_deleted_locked(const std::string & recording_id,
                                                    const std::vector<FaultId> & records, int64_t occurred_at_ns) {
  if (!audit_ || !audit_records(kTransitionRosbagDeleted)) {
    return;
  }
  std::vector<AuditEvent> events;
  events.reserve(records.size());
  for (const auto & id : records) {
    const auto fault = storage_->get_fault(id);
    if (!fault) {
      throw std::runtime_error("fault '" + id.fault_code + "' (owner " + id.owner + ") is not stored");
    }
    AuditEvent event;
    event.fault_code = id.fault_code;
    event.owner = id.owner == kSharedOwner ? std::string() : id.owner;
    event.transition = kTransitionRosbagDeleted;
    event.severity = fault->severity;
    event.status = fault->status;
    event.source_id = "delete_rosbag";
    event.description = "rosbag " + recording_id + " deleted";
    event.occurred_at_ns = occurred_at_ns;
    events.push_back(std::move(event));
  }

  try {
    audit_->append_all(events);
  } catch (const std::exception & e) {
    audit_dropped_writes_.fetch_add(events.size(), std::memory_order_relaxed);
    audit_healthy_.store(false, std::memory_order_relaxed);
    logf(log_, LogLevel::kError, config_.logger_name,
         "Failed to append the rosbag_deleted audit records of recording '%s': %s [audit dropped_writes=%" PRIu64 "]",
         recording_id.c_str(), e.what(), audit_dropped_writes_.load(std::memory_order_relaxed));
    if (audit_fail_closed_) {
      throw;
    }
  }
}

void FaultManagerCore::run_status_action(const FaultId & id, const std::function<bool()> & action) {
  std::lock_guard<std::mutex> lock(mutex_);
  // The server may still apply that write: the status read under the mutex is not final.
  if (queued_write_of_locked(id)) {
    throw StorageUnavailableError("status action of '" + id.fault_code + "' (owner " + id.owner +
                                  ") waits: an earlier write of the record has an unknown commit outcome");
  }
  if (action()) {
    last_capture_times_.erase(id);
  }
}

bool FaultManagerCore::tick(int64_t wall_now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  const QueueFlag flag(queued_writes_, writes_queued_);
  announce_queued_writes_locked();
  const int64_t auto_confirm_period_ns = seconds_to_ns(kAutoConfirmPeriodSec);
  const int64_t cleanup_period_ns = seconds_to_ns(config_.correlation_cleanup_interval_sec);

  if (wall_now_ns < last_tick_ns_) {
    auto_confirm_due_ns_ = std::min(auto_confirm_due_ns_, add_saturating(wall_now_ns, auto_confirm_period_ns));
    cleanup_due_ns_ = std::min(cleanup_due_ns_, add_saturating(wall_now_ns, cleanup_period_ns));
    last_tick_ns_ = wall_now_ns;
    return false;
  }
  last_tick_ns_ = wall_now_ns;

  // A job that fails is logged; its next run retries. AuditFailClosedError passes. An unavailable
  // storage is the caller's to log.
  std::exception_ptr unavailable;
  const auto run_job = [&](const char * name, const auto & job) {
    try {
      job();
    } catch (const AuditFailClosedError &) {
      throw;
    } catch (const StorageUnavailableError &) {
      if (!unavailable) {
        unavailable = std::current_exception();
      }
    } catch (const std::exception & e) {
      logf(log_, LogLevel::kError, config_.logger_name, "%s timer failed, the next tick retries: %s", name, e.what());
    }
  };
  bool confirmation_ran = false;
  if (config_.auto_confirm_after_sec > 0.0 && job_is_due(wall_now_ns, auto_confirm_due_ns_, auto_confirm_period_ns)) {
    auto_confirm_due_ns_ = next_due_ns(auto_confirm_due_ns_, wall_now_ns, auto_confirm_period_ns);
    auto_confirm_runs_.fetch_add(1, std::memory_order_relaxed);
    run_job("auto_confirm", [&]() {
      run_auto_confirm(wall_now_ns);
      confirmation_ran = true;
    });
  }
  if (correlation_ && job_is_due(wall_now_ns, cleanup_due_ns_, cleanup_period_ns)) {
    cleanup_due_ns_ = next_due_ns(cleanup_due_ns_, wall_now_ns, cleanup_period_ns);
    cleanup_runs_.fetch_add(1, std::memory_order_relaxed);
    run_job("correlation_cleanup", [&]() {
      // A queued write keeps the windows that were open at its commit.
      auto keep_from = std::chrono::steady_clock::now();
      if (!queued_writes_.empty()) {
        const auto & front = queued_writes_.front();
        keep_from = std::min(keep_from, std::holds_alternative<CommittedReport>(front)
                                            ? std::get<CommittedReport>(front).committed_at_steady
                                            : std::get<InDoubtClear>(front).cleared_at_steady);
      }
      correlation_->cleanup_expired(keep_from);
    });
  }
  if (unavailable) {
    std::rethrow_exception(unavailable);
  }
  return confirmation_ran;
}

bool FaultManagerCore::has_queued_writes() const {
  return writes_queued_.load(std::memory_order_acquire);
}

void FaultManagerCore::run_auto_confirm(int64_t wall_now_ns) {
  // Each record as the confirming transaction left it, in the order of the ids: the announcement needs no later
  // read.
  std::vector<fd::FaultRecord> confirmed;
  const std::vector<FaultId> ids = storage_->check_time_based_confirmation(wall_now_ns, &confirmed);
  // Committed: each one reaches the hook, also when its announcement below fails.
  const auto committed_at = std::chrono::steady_clock::now();
  for (const auto & id : ids) {
    hooks_.on_confirmed(id, committed_at);
  }
  for (size_t i = 0; i < ids.size() && i < confirmed.size(); ++i) {
    const FaultId & id = ids[i];
    const fd::FaultRecord & fault = confirmed[i];
    // Audit every timer-driven PREFAILED->CONFIRMED transition, or the audit log's verify() cannot see it.
    audit_transition(kTransitionConfirmed, fault, id, kAuditSourceAutoConfirm, wall_now_ns);
    // Same rules as the report path: a symptom muted by a root cause is not announced, and the
    // capture is not gated by muting.
    if (!correlation_ || !correlation_->is_muted(id)) {
      publish_event(fd::fault_event_type::kConfirmed, fault, clock_.now_ns());
    }
    capture_on_confirm(id, fault.severity);
  }
  if (!confirmed.empty()) {
    logf(log_, LogLevel::kInfo, config_.logger_name, "Auto-confirmed %zu PREFAILED fault(s) due to time threshold",
         confirmed.size());
  }
}

void FaultManagerCore::capture_on_confirm(const FaultId & id, uint8_t severity) {
  const double cooldown_sec = config_.snapshots_recapture_cooldown_sec;
  const bool cooldown_enabled = cooldown_sec > 0.0;
  const auto cooldown = std::chrono::duration<double>(cooldown_sec);
  const auto now = std::chrono::steady_clock::now();

  if (cooldown_enabled) {
    // Entries older than the cooldown can never gate a capture again; dropping them bounds the map.
    for (auto it = last_capture_times_.begin(); it != last_capture_times_.end();) {
      if (now - it->second >= cooldown) {
        it = last_capture_times_.erase(it);
      } else {
        ++it;
      }
    }
    if (last_capture_times_.find(id) != last_capture_times_.end()) {
      logf(log_, LogLevel::kDebug, config_.logger_name, "Skipping capture for '%s' (source %s) - cooldown active",
           id.fault_code.c_str(), id.owner.c_str());
      return;
    }
  }

  const CaptureResult outcome = hooks_.capture_now(id, severity);
  if (!cooldown_enabled) {
    return;
  }
  switch (outcome.result) {
    case CaptureEnqueue::kAccepted:
      last_capture_times_[id] = now;
      break;
    case CaptureEnqueue::kEvictedOldest:
      last_capture_times_[id] = now;
      // Keeps the evicted record retriable, and every record that joined its capture.
      last_capture_times_.erase(outcome.evicted_id);
      for (const auto & joined : outcome.evicted_joined) {
        last_capture_times_.erase(joined);
      }
      break;
    case CaptureEnqueue::kDroppedNewest:  // not recorded: a later re-confirmation may still capture
    case CaptureEnqueue::kShuttingDown:
    case CaptureEnqueue::kNone:
      break;
  }
}

bool FaultManagerCore::matches_entity(const std::vector<std::string> & reporting_sources,
                                      const std::string & entity_id) {
  for (const auto & source : reporting_sources) {
    if (source == entity_id) {
      return true;
    }

    // FQN suffix match: source ends with "/" + entity_id,
    // e.g. source="/powertrain/motor_controller" matches entity_id="motor_controller".
    std::string suffix = "/" + entity_id;
    if (source.size() > suffix.size() && source.substr(source.size() - suffix.size()) == suffix) {
      return true;
    }
  }
  return false;
}

std::string FaultManagerCore::validate(const fd::FaultReport & report) const {
  const std::string & logger = config_.logger_name;
  std::string validation_error = validate_fault_code(report.fault_code);
  if (!validation_error.empty()) {
    logf(log_, LogLevel::kWarn, logger, "ReportFault rejected: %s", validation_error.c_str());
    return validation_error;
  }

  if (report.kind != fd::ReportKind::kFailed && report.kind != fd::ReportKind::kPassed) {
    logf(log_, LogLevel::kWarn, logger, "ReportFault rejected: invalid event_type %d", static_cast<int>(report.kind));
    return "invalid event_type";
  }

  if (report.kind == fd::ReportKind::kFailed && !is_valid_severity(report.severity)) {
    logf(log_, LogLevel::kWarn, logger, "ReportFault rejected: invalid severity %d for FAILED event", report.severity);
    return "invalid severity";
  }

  if (report.source_id.empty()) {
    logf(log_, LogLevel::kWarn, logger, "ReportFault rejected: source_id cannot be empty");
    return "source_id cannot be empty";
  }

  if (report.source_id == kSharedOwner) {
    logf(log_, LogLevel::kWarn, logger, "ReportFault rejected: source_id '%s' is reserved", kSharedOwner);
    return std::string("source_id '") + kSharedOwner + "' is reserved";
  }
  return "";
}

std::vector<ReportOutcome> FaultManagerCore::report_batch(const std::vector<ReceivedReport> & received) {
  std::lock_guard<std::mutex> lock(mutex_);
  const QueueFlag flag(queued_writes_, writes_queued_);
  // Older than this batch: decided before it is written.
  announce_queued_writes_locked();
  // Per record, writes apply in arrival order: the batch waits while an earlier write of one of its records is
  // undecided.
  for (const auto & item : received) {
    const FaultId id = record_id_for(item.report.fault_code, item.report.source_id);
    if (queued_write_of_locked(id)) {
      const std::string reason = "ReportFault of '" + id.fault_code +
                                 "' waits: an earlier write of its record (owner " + id.owner +
                                 ") has an unknown commit outcome";
      logf(log_, LogLevel::kDebug, config_.logger_name, "%s", reason.c_str());
      throw StorageUnavailableError(reason);
    }
  }

  // Resolve the debounce config per report: global, then the entity override matching source_id,
  // then the fault code's own override.
  std::vector<BatchReport> batch;
  batch.reserve(received.size());
  for (const auto & [report, received_ns] : received) {
    BatchReport entry;
    // The record this report goes into: the source's own for a per_source code, else the code's shared one.
    entry.id = record_id_for(report.fault_code, report.source_id);
    entry.kind = report.kind;
    entry.severity = report.severity;
    entry.description = report.description;
    entry.source_id = report.source_id;
    entry.timestamp_ns = received_ns;
    entry.config = resolve_config(report.source_id, report.fault_code);
    batch.push_back(std::move(entry));
  }

  // Throws with nothing written, or with the commit in doubt; then nothing below runs.
  std::vector<BatchReportResult> results;
  try {
    results = storage_->apply_report_batch(batch);
  } catch (const FaultStorage::ReportBatchInDoubtException & e) {
    // A later read, or FaultStorage::commit_status(), decides each report.
    const auto in_doubt_at = std::chrono::steady_clock::now();
    for (size_t i = 0; i < received.size(); ++i) {
      logf(log_, LogLevel::kWarn, config_.logger_name,
           "ReportFault of '%s' may be stored, the commit outcome is unknown; a later read decides: %s",
           received[i].report.fault_code.c_str(), e.what());
      const auto & before = e.results()[i].before;
      if (received[i].report.kind == fd::ReportKind::kFailed &&
          !(before && before->status == fd::fault_status::kConfirmed)) {
        hooks_.on_confirm_candidate(batch[i].id);
      }
      queued_writes_.emplace_back(CommittedReport{received[i].report, batch[i].config, before, e.results()[i].is_new,
                                                  batch[i].timestamp_ns, in_doubt_at, batch[i].id, e.transaction_id()});
    }
    throw;
  }
  const auto committed_at_steady = std::chrono::steady_clock::now();

  std::vector<ReportOutcome> outcomes(received.size());
  for (size_t i = 0; i < received.size(); ++i) {
    const fd::FaultReport & report = received[i].report;
    outcomes[i].accepted = true;
    if (report.kind == fd::ReportKind::kFailed) {
      if (results[i].is_new) {
        logf(log_, LogLevel::kInfo, config_.logger_name, "New fault reported: %s (severity=%d, source=%s)",
             report.fault_code.c_str(), report.severity, report.source_id.c_str());
      } else {
        logf(log_, LogLevel::kDebug, config_.logger_name, "Fault updated: %s (source=%s)", report.fault_code.c_str(),
             report.source_id.c_str());
      }
    } else {
      logf(log_, LogLevel::kDebug, config_.logger_name, "PASSED event for fault: %s (source=%s)",
           report.fault_code.c_str(), report.source_id.c_str());
    }
    // Committed: a failure of what follows does not undo the report.
    try {
      // Only a per-source record confirms on its stored severity, so only there a report of another severity
      // needs explaining.
      const auto & before = results[i].before;
      if (before && report.kind == fd::ReportKind::kFailed && batch[i].id.owner != kSharedOwner &&
          report.severity != before->severity) {
        warn_severity_mismatch(report, before->severity);
      }
      const CommittedReport committed{report,
                                      batch[i].config,
                                      results[i].before,
                                      results[i].is_new,
                                      batch[i].timestamp_ns,
                                      committed_at_steady,
                                      batch[i].id,
                                      std::nullopt};
      announce_report(committed, results[i].after ? &*results[i].after : nullptr);
    } catch (const AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      logf(log_, LogLevel::kError, config_.logger_name, "Fault %s stored, but its follow-up failed: %s",
           report.fault_code.c_str(), e.what());
    }
  }
  return outcomes;
}

void FaultManagerCore::announce_report(const CommittedReport & committed, const fd::FaultRecord * fault_after) {
  const std::string & logger = config_.logger_name;
  const fd::FaultReport & report = committed.report;
  const bool failed = report.kind == fd::ReportKind::kFailed;
  const bool is_new = committed.is_new;
  const FaultId & id = committed.id;
  const std::string status_before = committed.before ? committed.before->status : "";
  const DebounceConfig & resolved_config = committed.config;
  const int64_t event_time_ns = committed.committed_at_ns;
  const auto publish = [&](const char * event_type) {
    publish_event(event_type, *fault_after, event_time_ns);
  };

  if (fault_after) {
    // Only for records the store holds: a PASSED for an unknown record writes nothing, so it must
    // not add an entry here either (the diagnostic bridge sends PASSED for every OK status).
    warn_on_conflicting_debounce_policy(id, report.source_id, resolved_config);

    // Process through correlation engine (if enabled). Only FAILED events correlate, as of their commit. A FAILED
    // that leaves the record HEALED (hysteresis) is not an active fault yet, so it neither mutes nor roots.
    bool should_mute = false;
    if (correlation_ && failed && fault_after->status != fd::fault_status::kHealed) {
      auto correlation_result = correlation_->process_fault(id, correlation::severity_to_string(report.severity),
                                                            committed.committed_at_steady);

      should_mute = correlation_result.should_mute;

      if (correlation_result.is_root_cause) {
        logf(log_, LogLevel::kDebug, logger, "Fault %s identified as root cause (rule=%s)", report.fault_code.c_str(),
             correlation_result.rule_id.c_str());
      } else if (should_mute) {
        logf(log_, LogLevel::kDebug, logger, "Fault %s muted as symptom of %s (rule=%s, delay=%ums)",
             report.fault_code.c_str(), correlation_result.root_cause_code.c_str(), correlation_result.rule_id.c_str(),
             correlation_result.delay_ms);
      } else if (!correlation_result.cluster_id.empty()) {
        logf(log_, LogLevel::kDebug, logger, "Fault %s added to cluster %s", report.fault_code.c_str(),
             correlation_result.cluster_id.c_str());
        // Log retroactively muted faults when cluster becomes active
        if (!correlation_result.retroactive_mute_ids.empty()) {
          logf(log_, LogLevel::kDebug, logger, "Cluster %s activated: retroactively muting %zu faults",
               correlation_result.cluster_id.c_str(), correlation_result.retroactive_mute_ids.size());
        }
      }
    }
    // The listing hides every record the engine holds muted, so the events follow the same
    // state: a muted symptom reported again after its root's window publishes nothing either.
    if (correlation_ && failed && !should_mute) {
      should_mute = correlation_->is_muted(id);
    }

    // Determine event type based on status transition
    bool just_confirmed = false;
    if (is_new && fault_after->status == fd::fault_status::kConfirmed) {
      // New fault immediately confirmed (e.g., CRITICAL severity or threshold=-1)
      if (!should_mute) {
        publish(fd::fault_event_type::kConfirmed);
      }
      just_confirmed = true;
    } else if (!is_new && status_before != fd::fault_status::kConfirmed &&
               fault_after->status == fd::fault_status::kConfirmed) {
      // Existing fault transitioned to CONFIRMED
      if (!should_mute) {
        publish(fd::fault_event_type::kConfirmed);
      }
      just_confirmed = true;
    } else if (!is_new && fault_after->status == fd::fault_status::kConfirmed) {
      // Record was already CONFIRMED, data updated (last_occurred, severity, reporting_sources). Not
      // occurrence_count: a re-report inside one occurrence does not touch it.
      if (!should_mute) {
        publish(fd::fault_event_type::kUpdated);
      }
    }
    // Note: PREFAILED/PREPASSED status changes don't emit events (debounce in progress)

    // A PASSED event can drive an existing fault past the healing threshold to
    // HEALED. That is the fault's END and must be audited (with a distinct kind
    // and source) so the timeline is complete, not just occurred+confirmed.
    const bool just_healed =
        !is_new && status_before != fd::fault_status::kHealed && fault_after->status == fd::fault_status::kHealed;

    // The end of a fault must reach the event stream too, or an SSE consumer keeps
    // showing a fault that is over. The cleared event type is reused so existing
    // consumers act on it; the payload's status = HEALED distinguishes auto-heal from
    // an acknowledged clear.
    //
    // A healed record ends its relations as a cleared one does: the symptoms of a rule with
    // auto_clear_with_root are cleared with it (one level, as a ClearFault cascades) and the end event
    // lists them; the other symptoms are unmuted and keep their status.
    if (just_healed) {
      std::vector<std::string> healed_symptoms;
      if (correlation_) {
        const std::vector<FaultId> symptoms = correlation_->process_clear(id).auto_cleared_symptoms;
        const std::string symptom_error =
            clear_symptoms(id, symptoms, kAuditSourceCorrelationAutoClear, healed_symptoms, nullptr);
        if (!symptom_error.empty()) {
          logf(log_, LogLevel::kWarn, logger, "Heal of '%s' cleared %zu of %zu symptoms: %s", id.fault_code.c_str(),
               healed_symptoms.size(), symptoms.size(), symptom_error.c_str());
        }
      }
      publish_event(fd::fault_event_type::kCleared, *fault_after, event_time_ns, healed_symptoms);
    }

    // Append tamper-evident audit records for the transitions that just happened.
    // Recorded regardless of correlation muting: muting affects display, not the
    // fact that the state transition occurred.
    if (is_new) {
      audit_transition(kTransitionOccurred, *fault_after, id, report.source_id, event_time_ns);
    }
    if (just_confirmed) {
      audit_transition(kTransitionConfirmed, *fault_after, id, report.source_id, event_time_ns);
    }
    if (just_healed) {
      audit_transition(kTransitionHealed, *fault_after, id, kAuditSourceAutoHeal, event_time_ns);
    }

    if (committed.before && committed.before->severity != fault_after->severity) {
      hooks_.on_severity_changed(id, fault_after->severity);
    }
    if (just_confirmed) {
      hooks_.on_confirmed(id, committed.committed_at_steady);
      capture_on_confirm(id, fault_after->severity);
    }
    // A heal that deletes the recordings lifts the cooldown as a clear does, or the next episode records nothing.
    if (just_healed && hooks_.on_healed(id, fault_after->severity)) {
      last_capture_times_.erase(id);
    }

    // PREFAILED starts the lazy_start rosbag capture
    bool just_prefailed = (is_new && fault_after->status == fd::fault_status::kPrefailed) ||
                          (!is_new && status_before != fd::fault_status::kPrefailed &&
                           fault_after->status == fd::fault_status::kPrefailed);
    if (just_prefailed) {
      hooks_.on_prefailed(id);
    }
  }
}

void FaultManagerCore::announce_queued_writes_locked() {
  const std::string & logger = config_.logger_name;
  const auto read_failed = [&](const std::exception & e) {
    const LogLevel level = queue_waiting_ ? LogLevel::kDebug : LogLevel::kWarn;
    logf(log_, level, logger, "%zu queued write(s) not announced yet, the read failed: %s", queued_writes_.size(),
         e.what());
    queue_waiting_ = true;
  };
  // Decided: a failure of the announcement must not fail the call that decided it.
  const auto announce = [&](const std::string & code, const auto & run) {
    try {
      run();
    } catch (const AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      logf(log_, LogLevel::kError, logger, "Queued write of '%s' decided, but its follow-up failed: %s", code.c_str(),
           e.what());
    }
  };
  while (!queued_writes_.empty()) {
    if (auto * queued = std::get_if<CommittedReport>(&queued_writes_.front())) {
      std::optional<fd::FaultRecord> fault;
      try {
        fault = storage_->get_fault(queued->id);
      } catch (const std::exception & e) {
        read_failed(e);
        return;
      }
      // A later report of the same record in the same batch hides this one's time: the transaction decides.
      auto status = FaultStorage::CommitStatus::kUnknown;
      if (!(fault && shows_commit(*queued, *fault)) && queued->transaction_id) {
        try {
          status = storage_->commit_status(*queued->transaction_id);
        } catch (const FaultStorage::IgnorableConnectionException & e) {
          read_failed(e);
          return;
        } catch (const std::exception & e) {
          logf(log_, LogLevel::kWarn, logger, "Asking whether the report of '%s' was committed failed: %s",
               queued->report.fault_code.c_str(), e.what());
        }
      }
      if (status == FaultStorage::CommitStatus::kInProgress) {
        // The storage ended the transaction's session: the next pass gets its outcome.
        logf(log_, LogLevel::kInfo, logger, "ReportFault of '%s' still runs on the server; it is asked about again",
             queued->report.fault_code.c_str());
        queue_waiting_ = true;
        return;
      }
      if (!(fault && shows_commit(*queued, *fault)) && status != FaultStorage::CommitStatus::kCommitted) {
        if (status != FaultStorage::CommitStatus::kNotCommitted) {
          logf(log_, LogLevel::kWarn, logger,
               "ReportFault of '%s' may be lost: the storage cannot tell whether it was committed",
               queued->report.fault_code.c_str());
          queued_writes_.pop_front();
          continue;
        }
        // Never applied: written again once, at its arrival time, then announced as its first commit would have been.
        logf(log_, LogLevel::kInfo, logger, "ReportFault of '%s' was not committed, writing it again",
             queued->report.fault_code.c_str());
        BatchReport entry;
        entry.id = queued->id;
        entry.kind = queued->report.kind;
        entry.severity = queued->report.severity;
        entry.description = queued->report.description;
        entry.source_id = queued->report.source_id;
        entry.timestamp_ns = queued->committed_at_ns;
        entry.config = queued->config;
        std::vector<BatchReportResult> results;
        try {
          results = storage_->apply_report_batch({entry});
        } catch (const FaultStorage::ReportBatchInDoubtException & e) {
          // In doubt again: it stays first in the queue, decided by its new transaction.
          if (!e.results().empty()) {
            queued->before = e.results().front().before;
            queued->is_new = e.results().front().is_new;
          }
          queued->transaction_id = e.transaction_id();
          logf(log_, LogLevel::kWarn, logger,
               "ReportFault of '%s' may be stored, the commit outcome is unknown; a later read decides: %s",
               queued->report.fault_code.c_str(), e.what());
          queue_waiting_ = true;
          return;
        } catch (const StorageUnavailableError & e) {
          read_failed(e);
          return;
        } catch (const std::exception & e) {
          logf(log_, LogLevel::kError, logger, "ReportFault of '%s' was not committed and is refused now: %s",
               queued->report.fault_code.c_str(), e.what());
          queued_writes_.pop_front();
          continue;
        }
        CommittedReport written = std::move(*queued);
        queued_writes_.pop_front();
        if (results.empty()) {
          continue;
        }
        written.before = results.front().before;
        written.is_new = results.front().is_new;
        const std::optional<fd::FaultRecord> after = results.front().after;
        announce(written.report.fault_code, [&]() {
          announce_report(written, after ? &*after : nullptr);
        });
        continue;
      }
      const CommittedReport committed = std::move(*queued);
      queued_writes_.pop_front();
      announce(committed.report.fault_code, [&]() {
        decide_report(committed, fault);
      });
      continue;
    }
    auto & queued = std::get<InDoubtClear>(queued_writes_.front());
    auto status = FaultStorage::CommitStatus::kUnknown;
    std::string unknown_reason = "the storage cannot tell whether it was committed";
    if (queued.transaction_id) {
      try {
        status = storage_->commit_status(*queued.transaction_id);
      } catch (const FaultStorage::IgnorableConnectionException & e) {
        read_failed(e);
        return;
      } catch (const std::exception & e) {
        unknown_reason = std::string("asking whether it was committed failed: ") + e.what();
      }
    }
    if (status == FaultStorage::CommitStatus::kInProgress) {
      // The storage ended the transaction's session: the next pass gets its outcome.
      logf(log_, LogLevel::kInfo, logger,
           "ClearFault of '%s' (owner %s) still runs on the server; it is asked about again",
           queued.id.fault_code.c_str(), queued.id.owner.c_str());
      queue_waiting_ = true;
      return;
    }
    const InDoubtClear clear = std::move(queued);
    queued_writes_.pop_front();
    if (status == FaultStorage::CommitStatus::kNotCommitted) {
      logf(log_, LogLevel::kInfo, logger, "ClearFault of '%s' (owner %s) is not announced: it was not committed",
           clear.id.fault_code.c_str(), clear.id.owner.c_str());
      continue;
    }
    if (status == FaultStorage::CommitStatus::kUnknown) {
      logf(log_, LogLevel::kWarn, logger, "ClearFault of '%s' (owner %s) is not announced: %s",
           clear.id.fault_code.c_str(), clear.id.owner.c_str(), unknown_reason.c_str());
      continue;
    }
    announce(clear.id.fault_code, [&]() {
      // A cleared record ends its relations whatever the flag says; the flag only skips the cascade.
      std::vector<FaultId> symptoms;
      if (correlation_) {
        auto clear_result = correlation_->process_clear(clear.id);
        if (!clear.skip_correlation_auto_clear) {
          symptoms = std::move(clear_result.auto_cleared_symptoms);
        }
      }
      ClearOutcome outcome;
      outcome.success = true;
      std::vector<FaultId> auto_cleared;
      announce_clear(clear.id, clear.before, symptoms, clear.cleared_at_ns, true, outcome, &auto_cleared,
                     clear.symptom ? kAuditSourceCorrelationAutoClear : kAuditSourceClearService);
      if (outcome.success) {
        hooks_.on_clear_committed(clear.id, auto_cleared, clear.cleared_at_steady);
      }
    });
  }
  if (queue_waiting_) {
    logf(log_, LogLevel::kInfo, logger, "The write queue is empty again");
    queue_waiting_ = false;
  }
}

void FaultManagerCore::decide_report(const CommittedReport & committed, const std::optional<fd::FaultRecord> & fault) {
  if (!fault) {
    return;
  }
  if (still_as_committed(committed, *fault)) {
    announce_report(committed, &*fault);
    return;
  }
  // A later write changed the fault: audit what the read still proves, announce nothing.
  fd::FaultRecord record = *fault;
  const bool confirmed =
      committed.report.kind == fd::ReportKind::kFailed && fault->confirmed_at_ns == committed.committed_at_ns;
  if (committed.is_new) {
    record.status = confirmed ? fd::fault_status::kConfirmed : fd::fault_status::kPrefailed;
    audit_transition(kTransitionOccurred, record, committed.id, committed.report.source_id, committed.committed_at_ns);
  }
  if (confirmed) {
    record.status = fd::fault_status::kConfirmed;
    audit_transition(kTransitionConfirmed, record, committed.id, committed.report.source_id, committed.committed_at_ns);
  }
  logf(log_, LogLevel::kInfo, config_.logger_name,
       "ReportFault of '%s' audited, not announced: the fault changed after it was stored",
       committed.report.fault_code.c_str());
}

bool FaultManagerCore::still_as_committed(const CommittedReport & committed, const fd::FaultRecord & fault) {
  if (fault.status == fd::fault_status::kCleared) {
    return false;  // no report leaves a fault CLEARED: a clear came after
  }
  const fd::FaultRecord none;
  const fd::FaultRecord & before = committed.before ? *committed.before : none;
  const int64_t at = committed.committed_at_ns;
  if (committed.report.kind == fd::ReportKind::kFailed) {
    // A FAILED sets last_occurred_ns, and confirmed_at_ns when it confirms. It leaves last_passed_ns.
    return fault.last_occurred_ns == at && fault.last_passed_ns == before.last_passed_ns &&
           (fault.confirmed_at_ns == before.confirmed_at_ns || fault.confirmed_at_ns == at);
  }
  // A PASSED sets last_passed_ns only. The time-based confirmation sets confirmed_at_ns.
  return fault.last_passed_ns == at && fault.last_occurred_ns == before.last_occurred_ns &&
         fault.confirmed_at_ns == before.confirmed_at_ns;
}

bool FaultManagerCore::shows_commit(const CommittedReport & committed, const fd::FaultRecord & fault) {
  // The report's own time, which no other write stores: a FAILED sets last_occurred_ns, a PASSED last_passed_ns.
  return committed.report.kind == fd::ReportKind::kFailed ? fault.last_occurred_ns == committed.committed_at_ns
                                                          : fault.last_passed_ns == committed.committed_at_ns;
}

ClearOutcome FaultManagerCore::clear_locked(const std::string & code, const std::string & source_id,
                                            bool skip_correlation_auto_clear) {
  const std::string & logger = config_.logger_name;
  ClearOutcome outcome;

  std::string validation_error = validate_fault_code(code);
  if (!validation_error.empty()) {
    outcome.message = validation_error;
    return outcome;
  }

  // Which record. Resolved before anything changes, so an ambiguous unscoped call
  // clears nothing at all rather than one arbitrary owner's record. A storage failure here is worth a retry;
  // "ambiguous" and "not found" are final.
  std::string resolve_error;
  bool unavailable = false;
  std::optional<FaultId> target;
  try {
    target = resolve_target_locked(code, source_id, resolve_error, &outcome.not_found, &unavailable);
  } catch (const StorageUnavailableError & e) {
    outcome.message = storage_unavailable(e);
    outcome.storage_unavailable = true;
    return outcome;
  }
  if (!target) {
    outcome.message = resolve_error;
    outcome.storage_unavailable = unavailable;
    if (outcome.not_found) {
      logf(log_, LogLevel::kWarn, logger, "Attempted to clear non-existent fault: %s", code.c_str());
    } else {
      logf(log_, LogLevel::kWarn, logger, "ClearFault rejected: %s", resolve_error.c_str());
    }
    return outcome;
  }
  const FaultId & id = *target;

  const auto connection_lost = [&](const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
  };

  // Storage first: a clear that the storage refuses must not change the correlation state. The fault is read in
  // the clear's own transaction: its event and audit record need no later read.
  std::optional<fd::FaultRecord> fault;
  bool cleared = false;
  std::chrono::steady_clock::time_point cleared_at;
  try {
    cleared = storage_->clear_fault(id, &fault);
    cleared_at = std::chrono::steady_clock::now();
  } catch (const FaultStorage::CommitInDoubtException & e) {
    // Answered as failed. FaultStorage::commit_status() decides later whether it is announced. storage_unavailable
    // stays false: the writer does not send it again.
    logf(log_, LogLevel::kWarn, logger,
         "ClearFault of '%s' may be stored, the commit outcome is unknown; the storage decides later: %s", code.c_str(),
         e.what());
    outcome.message = storage_unavailable(e);
    if (fault) {
      queued_writes_.emplace_back(InDoubtClear{id, skip_correlation_auto_clear, e.transaction_id(), std::move(fault),
                                               clock_.now_ns(), std::chrono::steady_clock::now()});
    }
    return outcome;
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    connection_lost(e);
    outcome.message = storage_unavailable(e);
    outcome.storage_unavailable = true;
    return outcome;
  } catch (const StorageUnavailableError & e) {
    outcome.message = storage_unavailable(e);
    outcome.storage_unavailable = true;
    return outcome;
  }

  // Then the correlation engine. A cleared record ends its relations whatever the flag says: its muted
  // symptoms are unmuted and it stops muting later reports. Symptoms come back as the exact records the
  // root cause muted.
  // `skip_correlation_auto_clear` lets the caller opt out of cascade-clearing
  // correlated symptom faults. Per-entity DELETE routes set it to true
  // so they cannot reach across entity boundaries via the correlation graph.
  std::vector<FaultId> symptoms;
  if (correlation_) {
    auto clear_result = correlation_->process_clear(id);
    if (!skip_correlation_auto_clear) {
      symptoms = std::move(clear_result.auto_cleared_symptoms);
    }
  }

  outcome.success = cleared;
  if (!cleared) {
    outcome.not_found = true;
    outcome.message = "Fault not found: " + code;
    logf(log_, LogLevel::kWarn, logger, "Attempted to clear non-existent fault: %s", code.c_str());
    return outcome;
  }

  std::vector<FaultId> auto_cleared;
  announce_clear(id, fault, symptoms, 0, false, outcome, &auto_cleared, kAuditSourceClearService);
  if (outcome.success) {
    hooks_.on_clear_committed(id, auto_cleared, cleared_at);
  }
  return outcome;
}

std::string FaultManagerCore::clear_symptoms(const FaultId & root, const std::vector<FaultId> & symptoms,
                                             const char * audit_source, std::vector<std::string> & cleared_codes,
                                             std::vector<FaultId> * cleared_ids) {
  const std::string & logger = config_.logger_name;
  std::string symptom_error;
  for (const auto & symptom_id : symptoms) {
    const std::string & symptom_code = symptom_id.fault_code;
    if (queued_write_of_locked(symptom_id)) {
      // Per record, writes apply in arrival order.
      symptom_error =
          "Fault storage unavailable: an earlier write of symptom '" + symptom_code + "' has an unknown commit outcome";
      break;
    }
    last_capture_times_.erase(symptom_id);
    std::optional<fd::FaultRecord> symptom;
    try {
      storage_->clear_fault(symptom_id, &symptom);
      if (!symptom) {
        continue;  // No such record: nothing cleared, so nothing to list.
      }
    } catch (const FaultStorage::CommitInDoubtException & e) {
      logf(log_, LogLevel::kWarn, logger,
           "Auto-clear of symptom '%s' may be stored, the commit outcome is unknown; the storage decides later: %s",
           symptom_code.c_str(), e.what());
      symptom_error = storage_unavailable(e);
      if (symptom) {
        queued_writes_.emplace_back(InDoubtClear{symptom_id, true, e.transaction_id(), std::move(symptom),
                                                 clock_.now_ns(), std::chrono::steady_clock::now(), true});
      }
      break;
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
      symptom_error = storage_unavailable(e);
      break;
    } catch (const std::exception & e) {
      logf(log_, LogLevel::kError, logger, "Auto-clear of symptom '%s' of '%s' failed: %s", symptom_code.c_str(),
           root.fault_code.c_str(), e.what());
      symptom_error = storage_unavailable(e);
      break;
    }
    // The cascade goes one level: a cleared symptom that was itself a root releases its own symptoms.
    if (correlation_) {
      correlation_->process_clear(symptom_id);
    }
    if (symptom) {
      symptom->status = fd::fault_status::kCleared;
      audit_transition(kTransitionCleared, *symptom, symptom_id, audit_source, clock_.now_ns());
    }
    logf(log_, LogLevel::kDebug, logger, "Auto-cleared symptom: %s (root cause: %s)", symptom_code.c_str(),
         root.fault_code.c_str());
    // Also cleanup rosbag for auto-cleared records
    hooks_.on_cleared(symptom_id, symptom ? symptom->severity : uint8_t{0});
    cleared_codes.push_back(symptom_code);
    if (cleared_ids) {
      cleared_ids->push_back(symptom_id);
    }
  }

  return symptom_error;
}

void FaultManagerCore::announce_clear(const FaultId & id, const std::optional<fd::FaultRecord> & fault,
                                      const std::vector<FaultId> & symptoms, int64_t cleared_at_ns, bool late,
                                      ClearOutcome & outcome, std::vector<FaultId> * auto_cleared,
                                      const char * audit_source) {
  const std::string & logger = config_.logger_name;
  const std::string & code = id.fault_code;

  // Evict cooldown tracking for the cleared record
  last_capture_times_.erase(id);
  // A cleared record starts over, and dropping its lines keeps the set to the records that exist.
  severity_mismatch_logged_.erase(
      severity_mismatch_logged_.lower_bound({id.fault_code, id.owner, 0}),
      severity_mismatch_logged_.upper_bound({id.fault_code, id.owner, std::numeric_limits<uint8_t>::max()}));

  // Auto-clear correlated symptoms, each read in its own clear's transaction. A storage error stops the loop; the
  // clears committed so far are announced and listed. A symptom clear of unknown outcome is queued like a ClearFault
  // and is not listed in this clear's event.
  std::vector<std::string> auto_cleared_codes;
  const std::string symptom_error =
      clear_symptoms(id, symptoms, kAuditSourceCorrelationAutoClear, auto_cleared_codes, auto_cleared);

  outcome.auto_cleared_codes = auto_cleared_codes;
  if (auto_cleared_codes.empty()) {
    outcome.message = "Fault cleared: " + code;
  } else {
    outcome.message =
        "Fault cleared: " + code + " (auto-cleared " + std::to_string(auto_cleared_codes.size()) + " symptoms)";
  }
  logf(log_, LogLevel::kInfo, logger, "Fault cleared: %s (owner=%s, auto-cleared %zu symptoms)", code.c_str(),
       id.owner.c_str(), auto_cleared_codes.size());

  // Cleanup rosbag for the cleared record (auto_cleanup handled inside RosbagCapture)
  hooks_.on_cleared(id, fault ? fault->severity : uint8_t{0});

  // The clear changes only the status of the record.
  if (fault) {
    fd::FaultRecord record = *fault;
    record.status = fd::fault_status::kCleared;
    publish_event(fd::fault_event_type::kCleared, record, late ? cleared_at_ns : clock_.now_ns(), auto_cleared_codes);
    audit_transition(kTransitionCleared, record, id, audit_source, late ? cleared_at_ns : clock_.now_ns());
  }
  if (!symptom_error.empty()) {
    outcome.success = false;
    outcome.message = symptom_error;
  }
}

ListOutcome FaultManagerCore::list_locked(const ListQuery & query) {
  const std::string & logger = config_.logger_name;
  ListOutcome outcome;
  std::vector<FaultEntry> entries;
  try {
    entries = storage_->list_fault_entries(query.filter_by_severity, query.severity, query.statuses);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
    return outcome;
  }

  // Include correlation data if engine is enabled
  if (correlation_) {
    // Always include counts
    outcome.muted_count = correlation_->get_muted_count();
    outcome.cluster_count = correlation_->get_cluster_count();

    if (query.include_muted) {
      const auto muted_faults = correlation_->get_muted_faults();
      outcome.muted_faults.reserve(muted_faults.size());
      for (const auto & muted : muted_faults) {
        MutedFault info;
        info.fault_code = muted.fault_code;
        info.source_id = muted.owner;
        info.root_cause_code = muted.root_cause_code;
        info.root_cause_source_id = muted.root_cause_owner;
        info.rule_id = muted.rule_id;
        info.delay_ms = muted.delay_ms;
        outcome.muted_faults.push_back(info);
      }
    } else {
      // Hide the muted RECORDS, never every record of a muted code: a record the engine never muted
      // stays in the default view.
      entries.erase(std::remove_if(entries.begin(), entries.end(),
                                   [this](const FaultEntry & entry) {
                                     return correlation_->is_muted(entry.id);
                                   }),
                    entries.end());
    }

    if (query.include_clusters) {
      auto clusters = correlation_->get_clusters();
      outcome.clusters.reserve(clusters.size());
      for (const auto & cluster : clusters) {
        ClusterSummary info;
        info.cluster_id = cluster.cluster_id;
        info.rule_id = cluster.rule_id;
        info.rule_name = cluster.rule_name;
        info.label = cluster.label;
        info.representative_code = cluster.representative_code;
        info.representative_owner = cluster.representative_owner;
        info.representative_severity = cluster.representative_severity;
        info.fault_codes = cluster.fault_codes;
        info.fault_owners = cluster.fault_owners;
        info.count = static_cast<uint32_t>(cluster.fault_codes.size());
        info.first_at_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(cluster.first_at.time_since_epoch()).count();
        info.last_at_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(cluster.last_at.time_since_epoch()).count();
        outcome.clusters.push_back(info);
      }
    }
  }

  outcome.faults.reserve(entries.size());
  for (auto & entry : entries) {
    outcome.faults.push_back(std::move(entry.record));
  }

  logf(log_, LogLevel::kDebug, logger, "ListFaults returned %zu faults (muted=%u, clusters=%u)", outcome.faults.size(),
       outcome.muted_count, outcome.cluster_count);
  return outcome;
}

FaultDetail FaultManagerCore::get_locked(const std::string & code, const std::string & source_id,
                                         std::vector<std::pair<size_t, std::string>> & rosbag_paths) {
  const std::string & logger = config_.logger_name;
  FaultDetail detail;
  logf(log_, LogLevel::kDebug, logger, "GetFault request for: %s", code.c_str());

  std::string validation_error = validate_fault_code(code);
  if (!validation_error.empty()) {
    detail.error_message = validation_error;
    return detail;
  }

  // Each storage failure ends the call with what has been filled so far and success = false.
  const auto unavailable = [&](const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
    detail.success = false;
    detail.error_message = storage_unavailable(e);
    return detail;
  };

  // Which record
  std::string resolve_error;
  const auto target = resolve_target_locked(code, source_id, resolve_error, &detail.not_found);
  if (!target) {
    detail.error_message = resolve_error;
    return detail;
  }
  const FaultId & id = *target;

  std::optional<fd::FaultRecord> fault;
  try {
    fault = storage_->get_fault(id);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    return unavailable(e);
  }
  if (!fault) {
    detail.not_found = true;
    detail.error_message = "Fault not found: " + code;
    return detail;
  }

  detail.success = true;
  detail.fault = *fault;
  detail.first_occurrence_ns = fault->first_occurred_ns;
  detail.last_occurrence_ns = fault->last_occurred_ns;

  // Get freeze frame snapshots from storage
  std::vector<SnapshotData> stored_snapshots = {};
  try {
    stored_snapshots = storage_->get_snapshots(id);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    return unavailable(e);
  }
  for (const auto & stored_snapshot : stored_snapshots) {
    SnapshotEntry snapshot;
    snapshot.type = kSnapshotFreezeFrame;
    snapshot.name = extract_topic_name(stored_snapshot.topic);
    snapshot.data = stored_snapshot.data;
    snapshot.topic = stored_snapshot.topic;
    snapshot.message_type = stored_snapshot.message_type;
    snapshot.captured_at_ns = stored_snapshot.captured_at_ns;
    detail.snapshots.push_back(snapshot);
  }

  // Per-topic snapshots are deleted on clear_fault unless snapshots.retain_on_clear is set, but
  // the compact freeze-frame row is retained either way. When no snapshots remain, serve the
  // retained frame so the confirmed-state record stays observable after acknowledgement.
  //
  // With retention on, snapshots never run out, so "none left" would never fire and the frame -
  // which is the state at the MOST RECENT confirmation - would stay hidden behind snapshots of
  // earlier occurrences. Serve it in that case too.
  if (stored_snapshots.empty() || storage_->retains_snapshots_on_clear()) {
    std::optional<FreezeFrameData> frame;
    try {
      frame = storage_->get_freeze_frame(id);
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      return unavailable(e);
    }
    if (frame) {
      SnapshotEntry snapshot;
      snapshot.type = kSnapshotFreezeFrame;
      snapshot.name = "freeze_frame";
      snapshot.data = frame->data;
      // topic/message_type left empty: the frame aggregates values from multiple topics
      snapshot.captured_at_ns = frame->captured_at_ns;
      detail.snapshots.push_back(snapshot);
    }
  }

  // One entry per recording, newest first. A fault that keeps re-confirming leaves a
  // trail of black boxes, and every one of them needs its own addressable id here -
  // this list is the only place the fault itself advertises them.
  std::vector<std::pair<size_t, std::string>> paths;
  try {
    for (const auto & rosbag_info : storage_->get_rosbag_files(id)) {
      SnapshotEntry rosbag_snapshot;
      rosbag_snapshot.type = kSnapshotRosbag;
      rosbag_snapshot.name = "rosbag_" + rosbag_info.recording_id;
      // The RECORDING, not the fault code: several recordings of one fault would
      // otherwise all carry the same id and collapse into one download.
      rosbag_snapshot.bulk_data_id = rosbag_info.recording_id;
      // Stored directory total; get() replaces it with the size of the named storage files.
      rosbag_snapshot.size_bytes = rosbag_info.size_bytes;
      rosbag_snapshot.duration_sec = rosbag_info.duration_sec;
      rosbag_snapshot.format = rosbag_info.format;
      rosbag_snapshot.captured_at_ns = rosbag_info.created_at_ns;
      paths.emplace_back(detail.snapshots.size(), rosbag_info.file_path);
      detail.snapshots.push_back(rosbag_snapshot);
    }
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    return unavailable(e);
  }
  rosbag_paths = std::move(paths);

  logf(log_, LogLevel::kDebug, logger, "GetFault returned fault '%s' with %zu snapshots", code.c_str(),
       detail.snapshots.size());
  return detail;
}

DebounceConfig FaultManagerCore::resolve_config(const std::string & source_id, const std::string & fault_code) const {
  DebounceConfig config = global_debounce_;
  if (entity_resolver_) {
    config = entity_resolver_->resolve(source_id, global_debounce_);
  }
  // The fault code is the last layer: it is what the debounce counter belongs to, so an
  // override on it settles the policy whichever source reported.
  if (fault_code_resolver_) {
    config = fault_code_resolver_->resolve(fault_code, config);
  }
  // Defensive: the merged config is validated at load time, but never hand the storage backend a
  // config that violates confirmation_threshold < 0 <= healing_threshold (the counter would stick).
  sanitize_debounce_config(config);
  return config;
}

void FaultManagerCore::warn_severity_mismatch(const fd::FaultReport & report, uint8_t stored_severity) {
  if (!severity_mismatch_logged_.emplace(report.fault_code, report.source_id, report.severity).second) {
    return;
  }
  logf(log_, LogLevel::kWarn, config_.logger_name,
       "Fault '%s' reported with severity %s by '%s', but its record is stored as %s. A record has one "
       "severity and keeps the highest ever reported. Check the reporter's configuration. Logged "
       "once per code, source and severity until the record is cleared or the node restarts.",
       report.fault_code.c_str(), severity_name(report.severity), report.source_id.c_str(),
       severity_name(stored_severity));
}

void FaultManagerCore::warn_on_conflicting_debounce_policy(const FaultId & id, const std::string & source_id,
                                                           const DebounceConfig & resolved) {
  if (id.owner != kSharedOwner) {
    return;
  }
  auto [it, inserted] =
      debounce_policy_witness_.try_emplace(id.fault_code, DebouncePolicyWitness{resolved, source_id, false});
  if (inserted || it->second.warned || debounce_policy_equal(it->second.config, resolved)) {
    return;
  }

  // One counter, two policies: the report that arrives decides the transition, so the other
  // source's debounce policy is bypassed for as long as both report this code.
  it->second.warned = true;
  logf(log_, LogLevel::kWarn, config_.logger_name,
       "Fault code '%s' is debounced two ways: '%s' resolves confirmation=%d healing_enabled=%s healing=%d, "
       "'%s' resolves confirmation=%d healing_enabled=%s healing=%d. The debounce counter belongs to the shared "
       "record of the fault code, so whichever source reports decides the transition and the other policy is "
       "bypassed. Pin confirmation_threshold, healing_enabled and healing_threshold for this code in "
       "fault_thresholds.config_file, or set per_source: true there to give each source its own record.",
       id.fault_code.c_str(), it->second.source_id.c_str(), it->second.config.confirmation_threshold,
       it->second.config.healing_enabled ? "true" : "false", it->second.config.healing_threshold, source_id.c_str(),
       resolved.confirmation_threshold, resolved.healing_enabled ? "true" : "false", resolved.healing_threshold);
}

void FaultManagerCore::audit_transition(const char * transition, const fd::FaultRecord & fault, const FaultId & id,
                                        const std::string & source_id, int64_t occurred_at_ns) {
  if (!audit_ || !audit_records(transition)) {
    return;
  }

  AuditEvent event;
  event.fault_code = fault.fault_code;
  event.transition = transition;
  event.severity = fault.severity;
  event.status = fault.status;
  event.source_id = source_id;
  event.owner = id.owner == kSharedOwner ? std::string() : id.owner;
  event.description = fault.description;
  event.occurred_at_ns = occurred_at_ns;

  try {
    audit_->append(event);
  } catch (const std::exception & e) {
    // A dropped append is a hole in the chain that verify() can never see (it
    // proves nothing was deleted, not that everything was written). The fault-
    // state transition that triggered this has ALREADY committed to the fault
    // store, which is a SEPARATE SQLite database: there is no cross-DB atomicity,
    // so this failure does NOT (and cannot) roll that change back. All we can do
    // is make the broken audit loud and observable via the health signals.
    audit_dropped_writes_.fetch_add(1, std::memory_order_relaxed);
    audit_healthy_.store(false, std::memory_order_relaxed);
    const uint64_t dropped = audit_dropped_writes_.load(std::memory_order_relaxed);
    logf(log_, LogLevel::kError, config_.logger_name,
         "Failed to append audit record for '%s' (%s): %s [audit dropped_writes=%" PRIu64 "]", fault.fault_code.c_str(),
         transition, e.what(), dropped);
    if (audit_fail_closed_) {
      // Fail-fast: the node's entry points let this type through, so the process ends. The
      // fault-state change already committed and is not rolled back.
      logf(log_, LogLevel::kFatal, config_.logger_name,
           "audit_log.fail_closed is set: audit append failed for '%s' (%s); the audit chain is now "
           "incomplete and requires operator action. The already-committed fault-state change is NOT "
           "rolled back (the fault store is a separate database).",
           fault.fault_code.c_str(), transition);
      throw AuditFailClosedError(e.what());
    }
  }
}

bool FaultManagerCore::audit_records(const std::string & transition) const {
  return !audit_confirmed_only_ || transition == kTransitionConfirmed || transition == kTransitionRosbagDeleted;
}

void FaultManagerCore::publish_event(const char * event_type, const fd::FaultRecord & fault, int64_t timestamp_ns,
                                     const std::vector<std::string> & auto_cleared_codes) {
  fd::FaultEventRecord event;
  event.event_type = event_type;
  event.fault = fault;
  event.timestamp_ns = timestamp_ns;
  event.auto_cleared_codes = auto_cleared_codes;

  events_.publish(event);

  logf(log_, LogLevel::kDebug, config_.logger_name, "Published fault event: %s for fault_code=%s", event_type,
       fault.fault_code.c_str());
}

}  // namespace ros2_medkit_fault_manager::core
