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
#include <unordered_set>
#include <utility>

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

ClearOutcome FaultManagerCore::clear(const std::string & code, bool skip_correlation_auto_clear) {
  std::lock_guard<std::mutex> lock(mutex_);
  const QueueFlag flag(queued_writes_, writes_queued_);
  announce_queued_writes_locked();
  // Per code, writes apply in arrival order.
  if (queued_write_of_locked(code)) {
    const std::string reason =
        "ClearFault of '" + code + "' waits: an earlier write of the code has an unknown commit outcome";
    logf(log_, LogLevel::kDebug, config_.logger_name, "%s", reason.c_str());
    ClearOutcome outcome;
    outcome.message = storage_unavailable(StorageUnavailableError(reason));
    outcome.storage_unavailable = true;
    return outcome;
  }
  return clear_locked(code, skip_correlation_auto_clear);
}

bool FaultManagerCore::queued_write_of_locked(const std::string & code) const {
  return std::any_of(queued_writes_.begin(), queued_writes_.end(), [&code](const QueuedWrite & write) {
    if (const auto * report = std::get_if<CommittedReport>(&write)) {
      return report->report.fault_code == code;
    }
    return std::get<InDoubtClear>(write).code == code;
  });
}

ListOutcome FaultManagerCore::list(const ListQuery & query) {
  std::lock_guard<std::mutex> lock(mutex_);
  return list_locked(query);
}

FaultDetail FaultManagerCore::get(const std::string & code) {
  std::vector<std::pair<size_t, std::string>> rosbag_paths;
  FaultDetail detail;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    detail = get_locked(code, rosbag_paths);
  }
  // Reads metadata.yaml per recording; outside the lock so fault reports do not wait on disk.
  for (const auto & [index, path] : rosbag_paths) {
    auto & entry = detail.snapshots[index];
    entry.size_bytes = rosbag_served_bytes(path, entry.size_bytes);
  }
  return detail;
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

void FaultManagerCore::record_transition(const char * transition, const fd::FaultRecord & fault,
                                         const std::string & source_id, int64_t occurred_at_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  audit_transition(transition, fault, source_id, occurred_at_ns);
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
  // Each fault as the confirming transaction left it: the announcement needs no later read.
  std::vector<fd::FaultRecord> confirmed;
  storage_->check_time_based_confirmation(wall_now_ns, &confirmed);
  for (const auto & fault : confirmed) {
    // Audit every timer-driven PREFAILED->CONFIRMED transition, or the audit log's verify() cannot see it.
    audit_transition(kTransitionConfirmed, fault, "auto_confirm_timer", wall_now_ns);
    // Same rules as the report path: a symptom muted by a root cause is not announced, and the
    // capture is not gated by muting.
    if (!correlation_ || !correlation_->is_muted(fault.fault_code)) {
      publish_event(fd::fault_event_type::kConfirmed, fault, clock_.now_ns());
    }
    capture_on_confirm(fault.fault_code);
  }
  if (!confirmed.empty()) {
    logf(log_, LogLevel::kInfo, config_.logger_name, "Auto-confirmed %zu PREFAILED fault(s) due to time threshold",
         confirmed.size());
  }
}

void FaultManagerCore::capture_on_confirm(const std::string & code) {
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
    if (last_capture_times_.find(code) != last_capture_times_.end()) {
      logf(log_, LogLevel::kDebug, config_.logger_name, "Skipping capture for '%s' - cooldown active", code.c_str());
      return;
    }
  }

  const CaptureResult outcome = hooks_.capture_now(code);
  if (!cooldown_enabled) {
    return;
  }
  switch (outcome.result) {
    case CaptureEnqueue::kAccepted:
      last_capture_times_[code] = now;
      break;
    case CaptureEnqueue::kEvictedOldest:
      last_capture_times_[code] = now;
      last_capture_times_.erase(outcome.evicted_code);  // keeps the evicted fault retriable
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
  return "";
}

std::vector<ReportOutcome> FaultManagerCore::report_batch(const std::vector<ReceivedReport> & received) {
  std::lock_guard<std::mutex> lock(mutex_);
  const QueueFlag flag(queued_writes_, writes_queued_);
  // Older than this batch: decided before it is written.
  announce_queued_writes_locked();
  // Per code, writes apply in arrival order: the batch waits while an earlier write of one of its codes is undecided.
  for (const auto & item : received) {
    if (queued_write_of_locked(item.report.fault_code)) {
      const std::string reason = "ReportFault of '" + item.report.fault_code +
                                 "' waits: an earlier write of the code has an unknown commit outcome";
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
    entry.fault_code = report.fault_code;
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
      queued_writes_.emplace_back(CommittedReport{received[i].report, batch[i].config, e.results()[i].before,
                                                  e.results()[i].is_new, batch[i].timestamp_ns, in_doubt_at,
                                                  e.transaction_id()});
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
      const CommittedReport committed{report,
                                      batch[i].config,
                                      results[i].before,
                                      results[i].is_new,
                                      batch[i].timestamp_ns,
                                      committed_at_steady,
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
  const std::string status_before = committed.before ? committed.before->status : "";
  const DebounceConfig & resolved_config = committed.config;
  const int64_t event_time_ns = committed.committed_at_ns;
  const auto publish = [&](const char * event_type) {
    publish_event(event_type, *fault_after, event_time_ns);
  };

  if (fault_after) {
    // Only for codes the store holds: a PASSED for an unknown code writes nothing, so it must
    // not add an entry here either (the diagnostic bridge sends PASSED for every OK status).
    warn_on_conflicting_debounce_policy(report.fault_code, report.source_id, resolved_config);

    // Process through correlation engine (if enabled). Only FAILED events correlate, as of their commit.
    bool should_mute = false;
    if (correlation_ && failed) {
      auto correlation_result = correlation_->process_fault(
          report.fault_code, correlation::severity_to_string(report.severity), committed.committed_at_steady);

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
        if (!correlation_result.retroactive_mute_codes.empty()) {
          logf(log_, LogLevel::kDebug, logger, "Cluster %s activated: retroactively muting %zu faults",
               correlation_result.cluster_id.c_str(), correlation_result.retroactive_mute_codes.size());
        }
      }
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
      // Fault was already CONFIRMED, data updated (last_occurred, severity, sources).
      // Not occurrence_count: a re-report inside one occurrence does not touch it.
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
    if (just_healed) {
      publish(fd::fault_event_type::kCleared);
    }

    // Append tamper-evident audit records for the transitions that just happened.
    // Recorded regardless of correlation muting: muting affects display, not the
    // fact that the state transition occurred.
    if (is_new) {
      audit_transition(kTransitionOccurred, *fault_after, report.source_id, event_time_ns);
    }
    if (just_confirmed) {
      audit_transition(kTransitionConfirmed, *fault_after, report.source_id, event_time_ns);
    }
    if (just_healed) {
      audit_transition(kTransitionHealed, *fault_after, "auto_heal", event_time_ns);
    }

    if (just_confirmed) {
      capture_on_confirm(report.fault_code);
    }

    // PREFAILED starts the lazy_start rosbag capture
    bool just_prefailed = (is_new && fault_after->status == fd::fault_status::kPrefailed) ||
                          (!is_new && status_before != fd::fault_status::kPrefailed &&
                           fault_after->status == fd::fault_status::kPrefailed);
    if (just_prefailed) {
      hooks_.on_prefailed(report.fault_code);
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
        fault = storage_->get_fault(queued->report.fault_code);
      } catch (const std::exception & e) {
        read_failed(e);
        return;
      }
      // A later report of the same code in the same batch hides this one's time: the transaction decides.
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
        entry.fault_code = queued->report.fault_code;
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
      logf(log_, LogLevel::kInfo, logger, "ClearFault of '%s' still runs on the server; it is asked about again",
           queued.code.c_str());
      queue_waiting_ = true;
      return;
    }
    const InDoubtClear clear = std::move(queued);
    queued_writes_.pop_front();
    if (status == FaultStorage::CommitStatus::kNotCommitted) {
      logf(log_, LogLevel::kInfo, logger, "ClearFault of '%s' is not announced: it was not committed",
           clear.code.c_str());
      continue;
    }
    if (status == FaultStorage::CommitStatus::kUnknown) {
      logf(log_, LogLevel::kWarn, logger, "ClearFault of '%s' is not announced: %s", clear.code.c_str(),
           unknown_reason.c_str());
      continue;
    }
    announce(clear.code, [&]() {
      std::vector<std::string> symptom_codes;
      if (correlation_ && !clear.skip_correlation_auto_clear) {
        symptom_codes = correlation_->process_clear(clear.code).auto_cleared_codes;
      }
      ClearOutcome outcome;
      announce_clear(clear.code, clear.before, symptom_codes, clear.cleared_at_ns, true, outcome);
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
    audit_transition(kTransitionOccurred, record, committed.report.source_id, committed.committed_at_ns);
  }
  if (confirmed) {
    record.status = fd::fault_status::kConfirmed;
    audit_transition(kTransitionConfirmed, record, committed.report.source_id, committed.committed_at_ns);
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

ClearOutcome FaultManagerCore::clear_locked(const std::string & code, bool skip_correlation_auto_clear) {
  const std::string & logger = config_.logger_name;
  ClearOutcome outcome;

  std::string validation_error = validate_fault_code(code);
  if (!validation_error.empty()) {
    outcome.message = validation_error;
    return outcome;
  }

  const auto connection_lost = [&](const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
  };

  // Storage first: a clear that the storage refuses must not change the correlation state. The fault is read in
  // the clear's own transaction: its event and audit record need no later read.
  std::optional<fd::FaultRecord> fault;
  bool cleared = false;
  try {
    cleared = storage_->clear_fault(code, &fault);
  } catch (const FaultStorage::CommitInDoubtException & e) {
    // Answered as failed. FaultStorage::commit_status() decides later whether it is announced. storage_unavailable
    // stays false: the writer does not send it again.
    logf(log_, LogLevel::kWarn, logger,
         "ClearFault of '%s' may be stored, the commit outcome is unknown; the storage decides later: %s", code.c_str(),
         e.what());
    outcome.message = storage_unavailable(e);
    if (fault) {
      queued_writes_.emplace_back(InDoubtClear{code, skip_correlation_auto_clear, e.transaction_id(), std::move(fault),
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

  // Then the correlation engine (to get the auto-clear list).
  // `skip_correlation_auto_clear` lets the caller opt out of cascade-clearing
  // correlated symptom fault codes. Per-entity DELETE routes set it to true
  // so they cannot reach across entity boundaries via the correlation graph.
  std::vector<std::string> symptom_codes;
  if (correlation_ && !skip_correlation_auto_clear) {
    auto clear_result = correlation_->process_clear(code);
    symptom_codes = clear_result.auto_cleared_codes;
  }

  outcome.success = cleared;
  if (!cleared) {
    outcome.message = "Fault not found: " + code;
    logf(log_, LogLevel::kWarn, logger, "Attempted to clear non-existent fault: %s", code.c_str());
    return outcome;
  }

  announce_clear(code, fault, symptom_codes, 0, false, outcome);
  return outcome;
}

void FaultManagerCore::announce_clear(const std::string & code, const std::optional<fd::FaultRecord> & fault,
                                      const std::vector<std::string> & symptom_codes, int64_t cleared_at_ns, bool late,
                                      ClearOutcome & outcome) {
  const std::string & logger = config_.logger_name;

  // Evict cooldown tracking for the cleared fault and the auto-cleared symptoms
  last_capture_times_.erase(code);
  for (const auto & symptom_code : symptom_codes) {
    last_capture_times_.erase(symptom_code);
  }

  // Auto-clear correlated symptoms, each read in its own clear's transaction. A storage error stops this loop; the
  // clears committed so far are announced and listed. A symptom clear of unknown outcome is queued like a
  // ClearFault and is not listed in this clear's event.
  std::vector<std::string> auto_cleared_codes;
  std::string symptom_error;
  for (const auto & symptom_code : symptom_codes) {
    if (queued_write_of_locked(symptom_code)) {
      // Per code, writes apply in arrival order.
      symptom_error =
          "Fault storage unavailable: an earlier write of symptom '" + symptom_code + "' has an unknown commit outcome";
      break;
    }
    std::optional<fd::FaultRecord> symptom;
    try {
      storage_->clear_fault(symptom_code, &symptom);
    } catch (const FaultStorage::CommitInDoubtException & e) {
      logf(log_, LogLevel::kWarn, logger,
           "Auto-clear of symptom '%s' may be stored, the commit outcome is unknown; the storage decides later: %s",
           symptom_code.c_str(), e.what());
      symptom_error = storage_unavailable(e);
      if (symptom) {
        queued_writes_.emplace_back(InDoubtClear{symptom_code, true, e.transaction_id(), std::move(symptom),
                                                 clock_.now_ns(), std::chrono::steady_clock::now()});
      }
      break;
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
      symptom_error = storage_unavailable(e);
      break;
    } catch (const std::exception & e) {
      logf(log_, LogLevel::kError, logger, "Auto-clear of symptom '%s' of '%s' failed: %s", symptom_code.c_str(),
           code.c_str(), e.what());
      symptom_error = storage_unavailable(e);
      break;
    }
    if (symptom) {
      symptom->status = fd::fault_status::kCleared;
      audit_transition(kTransitionCleared, *symptom, "clear_service", clock_.now_ns());
    }
    logf(log_, LogLevel::kDebug, logger, "Auto-cleared symptom: %s (root cause: %s)", symptom_code.c_str(),
         code.c_str());
    // Also cleanup rosbag for auto-cleared faults
    hooks_.on_cleared(symptom_code);
    auto_cleared_codes.push_back(symptom_code);
  }

  outcome.auto_cleared_codes = auto_cleared_codes;
  if (auto_cleared_codes.empty()) {
    outcome.message = "Fault cleared: " + code;
  } else {
    outcome.message =
        "Fault cleared: " + code + " (auto-cleared " + std::to_string(auto_cleared_codes.size()) + " symptoms)";
  }
  logf(log_, LogLevel::kInfo, logger, "Fault cleared: %s (auto-cleared %zu symptoms)", code.c_str(),
       auto_cleared_codes.size());

  // Cleanup rosbag for the main fault (auto_cleanup handled inside RosbagCapture)
  hooks_.on_cleared(code);

  // The clear changes only the status of the record.
  if (fault) {
    fd::FaultRecord record = *fault;
    record.status = fd::fault_status::kCleared;
    publish_event(fd::fault_event_type::kCleared, record, late ? cleared_at_ns : clock_.now_ns(), auto_cleared_codes);
    audit_transition(kTransitionCleared, record, "clear_service", late ? cleared_at_ns : clock_.now_ns());
  }
  if (!symptom_error.empty()) {
    outcome.success = false;
    outcome.message = symptom_error;
  }
}

ListOutcome FaultManagerCore::list_locked(const ListQuery & query) {
  const std::string & logger = config_.logger_name;
  ListOutcome outcome;
  try {
    outcome.faults = storage_->list_faults(query.filter_by_severity, query.severity, query.statuses);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    logf(log_, LogLevel::kWarn, logger, "Failed to connect with the fault storage server: %s", e.what());
    return outcome;
  }

  // Include correlation data if engine is enabled
  if (correlation_) {
    // Always include counts
    outcome.muted_count = correlation_->get_muted_count();
    outcome.cluster_count = correlation_->get_cluster_count();

    auto muted_faults = correlation_->get_muted_faults();

    if (query.include_muted) {
      outcome.muted_faults.reserve(muted_faults.size());
      for (const auto & muted : muted_faults) {
        MutedFault info;
        info.fault_code = muted.fault_code;
        info.root_cause_code = muted.root_cause_code;
        info.rule_id = muted.rule_id;
        info.delay_ms = muted.delay_ms;
        outcome.muted_faults.push_back(info);
      }
    } else {
      // Build a set of muted codes for O(1) lookup.
      std::unordered_set<std::string> muted_codes;
      for (const auto & muted : muted_faults) {
        muted_codes.insert(muted.fault_code);
      }

      // Remove all faults whose code is muted, in one pass.
      auto & faults = outcome.faults;
      faults.erase(std::remove_if(faults.begin(), faults.end(),
                                  [&muted_codes](const fd::FaultRecord & fault) {
                                    return muted_codes.count(fault.fault_code) > 0;
                                  }),
                   faults.end());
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
        info.representative_severity = cluster.representative_severity;
        info.fault_codes = cluster.fault_codes;
        info.count = static_cast<uint32_t>(cluster.fault_codes.size());
        info.first_at_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(cluster.first_at.time_since_epoch()).count();
        info.last_at_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(cluster.last_at.time_since_epoch()).count();
        outcome.clusters.push_back(info);
      }
    }
  }

  logf(log_, LogLevel::kDebug, logger, "ListFaults returned %zu faults (muted=%u, clusters=%u)", outcome.faults.size(),
       outcome.muted_count, outcome.cluster_count);
  return outcome;
}

FaultDetail FaultManagerCore::get_locked(const std::string & code,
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

  std::optional<fd::FaultRecord> fault;
  try {
    fault = storage_->get_fault(code);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    return unavailable(e);
  }
  if (!fault) {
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
    stored_snapshots = storage_->get_snapshots(code);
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
      frame = storage_->get_freeze_frame(code);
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
    for (const auto & rosbag_info : storage_->get_rosbag_files(code)) {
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

void FaultManagerCore::warn_on_conflicting_debounce_policy(const std::string & fault_code,
                                                           const std::string & source_id,
                                                           const DebounceConfig & resolved) {
  auto [it, inserted] =
      debounce_policy_witness_.try_emplace(fault_code, DebouncePolicyWitness{resolved, source_id, false});
  if (inserted || it->second.warned || debounce_policy_equal(it->second.config, resolved)) {
    return;
  }

  // One counter, two policies: the report that arrives decides the transition, so the other
  // source's debounce policy is bypassed for as long as both report this code.
  it->second.warned = true;
  logf(log_, LogLevel::kWarn, config_.logger_name,
       "Fault code '%s' is debounced two ways: '%s' resolves confirmation=%d healing_enabled=%s healing=%d, "
       "'%s' resolves confirmation=%d healing_enabled=%s healing=%d. The debounce counter belongs to the fault "
       "code, so whichever source reports decides the transition and the other policy is bypassed. Pin "
       "confirmation_threshold, healing_enabled and healing_threshold for this code in "
       "fault_thresholds.config_file.",
       fault_code.c_str(), it->second.source_id.c_str(), it->second.config.confirmation_threshold,
       it->second.config.healing_enabled ? "true" : "false", it->second.config.healing_threshold, source_id.c_str(),
       resolved.confirmation_threshold, resolved.healing_enabled ? "true" : "false", resolved.healing_threshold);
}

void FaultManagerCore::audit_transition(const char * transition, const fd::FaultRecord & fault,
                                        const std::string & source_id, int64_t occurred_at_ns) {
  if (!audit_) {
    return;
  }
  if (audit_confirmed_only_ && std::string(transition) != kTransitionConfirmed) {
    return;
  }

  AuditEvent event;
  event.fault_code = fault.fault_code;
  event.transition = transition;
  event.severity = fault.severity;
  event.status = fault.status;
  event.source_id = source_id;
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
