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

#include "ros2_medkit_fault_manager/core/report_writer.hpp"

#include <algorithm>
#include <exception>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <utility>

#include "ros2_medkit_fault_manager/fault_storage.hpp"

namespace ros2_medkit_fault_manager::core {

namespace {

constexpr auto kRetryFirst = std::chrono::milliseconds(50);
constexpr auto kRetryMax = std::chrono::milliseconds(1000);

bool same_report(const fd::FaultReport & a, const fd::FaultReport & b) {
  return a.fault_code == b.fault_code && a.kind == b.kind && a.severity == b.severity &&
         a.description == b.description && a.source_id == b.source_id;
}

}  // namespace

ReportWriter::ReportWriter(FaultManagerCore & core, ReportWriterConfig config, LogSink & log)
  : core_(core), config_(std::move(config)), log_(log), debug_logger_(config_.logger_name + ".writer") {
  thread_ = std::thread([this]() {
    run();
  });
}

ReportWriter::~ReportWriter() {
  stop();
}

ReportWriter::Submit ReportWriter::submit_report(const fd::FaultReport & valid_report, const std::string & client,
                                                 int64_t received_ns, ReportDone done) {
  const FaultId id = core_.record_id_for(valid_report.fault_code, valid_report.source_id);
  std::lock_guard<std::mutex> lock(mutex_);
  if (ReportDone * slot = merge_slot(valid_report, id, client)) {
    *slot = std::move(done);
    return Submit::kMerged;
  }
  if (stopping_) {
    return Submit::kStopping;
  }
  if (waiting_reports_ >= config_.max_waiting_reports) {
    return Submit::kFull;
  }
  ReportJob job;
  job.report = valid_report;
  job.id = id;
  job.client = client;
  job.received_ns = received_ns;
  job.done = std::move(done);
  pending_.emplace_back(std::move(job));
  ++waiting_reports_;
  logf(log_, LogLevel::kDebug, debug_logger_, "Report %s queued behind %zu job(s)", valid_report.fault_code.c_str(),
       pending_.size() - 1);
  cv_.notify_all();
  return Submit::kQueued;
}

void ReportWriter::submit_clear(const std::string & code, const std::string & source_id,
                                bool skip_correlation_auto_clear, ClearDone done) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_) {
    return;
  }
  const auto mark = [&code](ReportJob & job) {
    if (job.report.fault_code == code) {
      job.cleared_after = true;
    }
  };
  for (auto & queued : pending_) {
    if (auto * report = std::get_if<ReportJob>(&queued)) {
      mark(*report);
    }
  }
  std::for_each(in_flight_.begin(), in_flight_.end(), mark);
  std::for_each(answered_reports_.begin(), answered_reports_.end(), mark);
  ClearJob job;
  job.code = code;
  job.source_id = source_id;
  job.skip_correlation_auto_clear = skip_correlation_auto_clear;
  job.done = std::move(done);
  job.deadline = Clock::now() +
                 std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(config_.clear_timeout_sec));
  pending_.emplace_back(std::move(job));
  logf(log_, LogLevel::kDebug, debug_logger_, "ClearFault of %s queued behind %zu job(s)", code.c_str(),
       pending_.size() - 1);
  cv_.notify_all();
}

void ReportWriter::submit_tick(int64_t wall_now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_) {
    return;
  }
  // The newest tick goes last: it must see every report queued before it.
  pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                [](const Job & job) {
                                  return std::holds_alternative<TickJob>(job);
                                }),
                 pending_.end());
  pending_.emplace_back(TickJob{wall_now_ns});
  logf(log_, LogLevel::kDebug, debug_logger_, "Tick queued behind %zu job(s)", pending_.size() - 1);
  cv_.notify_all();
}

std::vector<std::function<void()>> ReportWriter::take_answers() {
  std::vector<std::function<void()>> answers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    answers.reserve(answered_reports_.size() + answered_clears_.size());
    for (auto & job : answered_reports_) {
      answers.emplace_back([done = std::move(job.done), accepted = job.accepted]() {
        done(accepted);
      });
    }
    answered_reports_.clear();
    std::move(answered_clears_.begin(), answered_clears_.end(), std::back_inserter(answers));
    answered_clears_.clear();
    answers_out_ += answers.size();
  }
  return answers;
}

void ReportWriter::answers_sent(size_t count) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    answers_out_ -= std::min(count, answers_out_);
  }
  answers_sent_cv_.notify_all();
}

bool ReportWriter::has_job(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto of_record = [&id](const ReportJob & job) {
    return job.id == id;
  };
  for (const auto & job : pending_) {
    if (const auto * report = std::get_if<ReportJob>(&job); report && of_record(*report)) {
      return true;
    }
    if (const auto * clear = std::get_if<ClearJob>(&job); clear && clear->code == id.fault_code) {
      return true;
    }
  }
  return writing_clear_ == id.fault_code || std::any_of(in_flight_.begin(), in_flight_.end(), of_record) ||
         std::any_of(answered_reports_.begin(), answered_reports_.end(), of_record);
}

void ReportWriter::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  pending_.clear();
  in_flight_.clear();
  waiting_reports_ = 0;
}

bool ReportWriter::wait_answers_sent(std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  return answers_sent_cv_.wait_for(lock, timeout, [this]() {
    return answered_reports_.empty() && answered_clears_.empty() && answers_out_ == 0;
  });
}

size_t ReportWriter::waiting_reports() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return waiting_reports_;
}

ReportWriter::ReportJob * ReportWriter::newest_report(const FaultId & id, const std::string & client) {
  const auto matches = [&](const ReportJob & job) {
    return job.client == client && job.id == id;
  };
  // Newest first: queued, then being written, then answered.
  for (auto it = pending_.rbegin(); it != pending_.rend(); ++it) {
    if (auto * queued = std::get_if<ReportJob>(&*it); queued && matches(*queued)) {
      return queued;
    }
  }
  for (auto it = in_flight_.rbegin(); it != in_flight_.rend(); ++it) {
    if (!it->finished && matches(*it)) {
      return &*it;
    }
  }
  for (auto it = answered_reports_.rbegin(); it != answered_reports_.rend(); ++it) {
    if (matches(*it)) {
      return &*it;
    }
  }
  return nullptr;
}

ReportDone * ReportWriter::merge_slot(const fd::FaultReport & report, const FaultId & id, const std::string & client) {
  ReportJob * newest = newest_report(id, client);
  if (newest == nullptr || newest->cleared_after || !same_report(newest->report, report)) {
    return nullptr;
  }
  return &newest->done;
}

void ReportWriter::run() {
  std::unique_lock<std::mutex> lock(mutex_);
  for (;;) {
    cv_.wait(lock, [this]() {
      return stopping_ || !pending_.empty();
    });
    if (stopping_) {
      return;
    }
    // A clear whose time ran out behind the previous job answers before the next one runs.
    expire_clears(outage_, lock);
    if (stopping_) {
      return;
    }
    if (pending_.empty()) {
      continue;
    }
    if (std::holds_alternative<ReportJob>(pending_.front())) {
      while (!pending_.empty() && std::holds_alternative<ReportJob>(pending_.front()) &&
             in_flight_.size() < config_.max_waiting_reports) {
        in_flight_.push_back(std::move(std::get<ReportJob>(pending_.front())));
        pending_.pop_front();
      }
      write_reports(lock);
      if (stopping_) {
        return;
      }
      in_flight_.clear();
    } else if (auto * clear = std::get_if<ClearJob>(&pending_.front())) {
      ClearJob job = std::move(*clear);
      pending_.pop_front();
      writing_clear_ = job.code;
      write_clear(job, lock);
      writing_clear_.reset();
    } else {
      const int64_t wall_now_ns = std::get<TickJob>(pending_.front()).wall_now_ns;
      pending_.pop_front();
      write_tick(wall_now_ns, lock);
    }
  }
}

void ReportWriter::write_reports(std::unique_lock<std::mutex> & lock) {
  enum class Result { kCommitted, kInDoubt, kUnavailable, kRefused };
  auto backoff = Clock::duration(kRetryFirst);
  // After a refused batch, each report is written alone.
  bool one_by_one = false;
  for (;;) {
    // Also between the attempts of one job: each is a batch of its own.
    expire_clears(outage_, lock);
    std::vector<size_t> indexes;
    std::vector<ReceivedReport> reports;
    for (size_t i = 0; i < in_flight_.size(); ++i) {
      if (in_flight_[i].finished) {
        continue;
      }
      indexes.push_back(i);
      reports.push_back(ReceivedReport{in_flight_[i].report, in_flight_[i].received_ns});
      if (one_by_one) {
        break;
      }
    }
    if (indexes.empty()) {
      return;
    }

    lock.unlock();
    Result result = Result::kCommitted;
    std::string error;
    bool wrote = false;
    try {
      SingleAttemptWrites one_attempt;
      CommittedWrites writes;
      core_.report_batch(reports);
      wrote = writes.any();
    } catch (const AuditFailClosedError &) {
      throw;
    } catch (const FaultStorage::CommitInDoubtException & e) {
      // Before StorageUnavailableError, its base: a retry could apply the batch twice.
      result = Result::kInDoubt;
      error = e.what();
    } catch (const StorageUnavailableError & e) {
      result = Result::kUnavailable;
      error = e.what();
    } catch (const std::exception & e) {
      result = Result::kRefused;
      error = e.what();
    }
    lock.lock();

    switch (result) {
      case Result::kCommitted:
        if (wrote) {
          note_written();
        }
        backoff = kRetryFirst;
        finish_reports(indexes, true, lock);
        break;
      case Result::kInDoubt:
        // Never sent again. The core queued the batch; a later read or commit_status() announces it.
        finish_reports(indexes, false, lock);
        break;
      case Result::kRefused:
        if (indexes.size() > 1) {
          one_by_one = true;
          break;
        }
        logf(log_, LogLevel::kError, config_.logger_name, "ReportFault %s refused by the fault storage: %s",
             reports.front().report.fault_code.c_str(), error.c_str());
        finish_reports(indexes, false, lock);
        break;
      case Result::kUnavailable:
        note_unavailable(error);
        if (!wait_retry(backoff, lock)) {
          return;
        }
        backoff = std::min(backoff * 2, Clock::duration(kRetryMax));
        break;
    }
  }
}

void ReportWriter::write_clear(ClearJob & job, std::unique_lock<std::mutex> & lock) {
  if (Clock::now() >= job.deadline) {
    answer_expired_clear(std::move(job), false, lock);
    return;
  }
  auto backoff = Clock::duration(kRetryFirst);
  for (;;) {
    lock.unlock();
    ClearOutcome outcome;
    bool wrote = false;
    try {
      SingleAttemptWrites one_attempt;
      CommittedWrites writes;
      outcome = core_.clear(job.code, job.source_id, job.skip_correlation_auto_clear);
      wrote = writes.any();
    } catch (const AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      logf(log_, LogLevel::kError, config_.logger_name, "ClearFault failed: %s", e.what());
      outcome = ClearOutcome();
      outcome.message = storage_unavailable(e);
    }
    lock.lock();

    if (!outcome.storage_unavailable) {
      if (wrote) {
        note_written();
      }
    } else {
      note_unavailable(outcome.message);
      const auto now = Clock::now();
      if (now < job.deadline) {
        if (!wait_retry(std::min(backoff, job.deadline - now), lock)) {
          return;
        }
        backoff = std::min(backoff * 2, Clock::duration(kRetryMax));
        continue;
      }
      logf(log_, LogLevel::kWarn, config_.logger_name,
           "ClearFault of %s not applied: the fault storage stayed unavailable for %.1f s", job.code.c_str(),
           config_.clear_timeout_sec);
    }
    answer_clear(std::move(job.done), outcome, lock);
    return;
  }
}

void ReportWriter::write_tick(int64_t wall_now_ns, std::unique_lock<std::mutex> & lock) {
  lock.unlock();
  bool confirmation_ran = false;
  bool wrote = false;
  std::optional<std::string> unavailable;
  try {
    SingleAttemptWrites one_attempt;
    CommittedWrites writes;
    confirmation_ran = core_.tick(wall_now_ns);
    wrote = writes.any();
  } catch (const AuditFailClosedError &) {
    throw;
  } catch (const StorageUnavailableError & e) {
    unavailable = e.what();
  } catch (const std::exception & e) {
    logf(log_, LogLevel::kError, config_.logger_name, "Timer tick failed, the next tick retries: %s", e.what());
  }
  lock.lock();
  if (unavailable) {
    note_unavailable(*unavailable);
    logf(log_, LogLevel::kDebug, debug_logger_, "Tick refused by the fault storage, the next tick retries: %s",
         unavailable->c_str());
    return;
  }
  if (wrote) {
    note_written();
  }
  if (confirmation_ran) {
    // After the INFO: a reader of this line has seen the INFO of this pass.
    logf(log_, LogLevel::kDebug, debug_logger_, "Tick done: the time-based confirmation pass %s",
         wrote ? "wrote" : "only read");
  }
}

void ReportWriter::finish_reports(const std::vector<size_t> & indexes, bool accepted,
                                  std::unique_lock<std::mutex> & lock) {
  for (const size_t i : indexes) {
    auto & job = in_flight_[i];
    job.finished = true;
    --waiting_reports_;
    ReportJob answered;
    answered.report = job.report;
    answered.id = job.id;
    answered.client = job.client;
    answered.done = std::move(job.done);
    answered.accepted = accepted;
    answered.cleared_after = job.cleared_after;
    answered_reports_.push_back(std::move(answered));
  }
  wake(lock);
}

void ReportWriter::answer_clear(ClearDone done, const ClearOutcome & outcome, std::unique_lock<std::mutex> & lock) {
  answered_clears_.emplace_back([done = std::move(done), outcome]() {
    done(outcome);
  });
  wake(lock);
}

void ReportWriter::wake(std::unique_lock<std::mutex> & lock) {
  if (!config_.wake) {
    return;
  }
  lock.unlock();
  config_.wake();
  lock.lock();
}

bool ReportWriter::wait_retry(Clock::duration backoff, std::unique_lock<std::mutex> & lock) {
  const auto retry_at = Clock::now() + backoff;
  for (;;) {
    expire_clears(true, lock);
    if (stopping_) {
      return false;
    }
    if (Clock::now() >= retry_at) {
      return true;
    }
    auto wake_at = retry_at;
    for (const auto & job : pending_) {
      if (const auto * clear = std::get_if<ClearJob>(&job)) {
        wake_at = std::min(wake_at, clear->deadline);
      }
    }
    cv_.wait_until(lock, wake_at);
  }
}

void ReportWriter::expire_clears(bool unavailable, std::unique_lock<std::mutex> & lock) {
  const auto now = Clock::now();
  std::vector<ClearJob> expired;
  for (auto it = pending_.begin(); it != pending_.end();) {
    auto * clear = std::get_if<ClearJob>(&*it);
    if (clear && clear->deadline <= now) {
      expired.push_back(std::move(*clear));
      it = pending_.erase(it);
    } else {
      ++it;
    }
  }
  if (expired.empty()) {
    return;
  }
  for (auto & job : expired) {
    answer_expired_clear(std::move(job), unavailable, lock);
  }
}

void ReportWriter::answer_expired_clear(ClearJob job, bool unavailable, std::unique_lock<std::mutex> & lock) {
  // No storage call: the outage state stays as it is.
  ClearOutcome outcome;
  outcome.storage_unavailable = true;
  if (unavailable) {
    logf(log_, LogLevel::kWarn, config_.logger_name,
         "ClearFault of %s not applied: the fault storage stayed unavailable for %.1f s", job.code.c_str(),
         config_.clear_timeout_sec);
    outcome.message = storage_unavailable(std::runtime_error(last_error_));
  } else {
    logf(log_, LogLevel::kWarn, config_.logger_name,
         "ClearFault of %s not applied: it waited %.1f s behind other fault storage writes", job.code.c_str(),
         config_.clear_timeout_sec);
    outcome.message = "Fault storage busy: the clear waited behind other writes for clear_timeout_sec";
  }
  answer_clear(std::move(job.done), outcome, lock);
}

void ReportWriter::note_unavailable(const std::string & error) {
  last_error_ = error;
  if (outage_) {
    return;
  }
  outage_ = true;
  logf(log_, LogLevel::kError, config_.logger_name, "Fault storage unavailable, %zu report(s) wait and are retried: %s",
       waiting_reports_, error.c_str());
}

void ReportWriter::note_written() {
  if (!outage_) {
    return;
  }
  outage_ = false;
  logf(log_, LogLevel::kInfo, config_.logger_name, "Fault storage writes resumed, %zu report(s) wait",
       waiting_reports_);
}

}  // namespace ros2_medkit_fault_manager::core
