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

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/log_sink.hpp"

namespace ros2_medkit_fault_manager::core {

struct ReportWriterConfig {
  /// Most distinct reports that wait for a write, the batch in progress included.
  size_t max_waiting_reports{100};
  /// How long a ClearFault waits for a storage that is unavailable.
  double clear_timeout_sec{3.0};
  std::string logger_name{"fault_manager"};
  /// Called on the writer thread, with no writer lock held, when answers wait for take_answers().
  std::function<void()> wake;
};

/// Answer of a report: true once it is committed, false when the storage refused its content or the
/// outcome of its commit is unknown.
using ReportDone = std::function<void(bool accepted)>;
using ClearDone = std::function<void(const ClearOutcome &)>;

/// Runs every fault-state write of the core on one thread, in arrival order. The core decides its
/// writes of unknown commit outcome inside these calls, so on this thread too.
///
/// Consecutive reports are written as one batch; a clear or a tick runs alone. A report is a resend
/// and merges into the client's newest report of its record when it is identical to it in all five
/// fields, that report's answer is not yet taken, and no ClearFault of the code came after it. Only
/// the newest request of the client is answered. Any other report is a new event. Reports of
/// different clients never merge. A storage that is unavailable is retried with a capped backoff;
/// one ERROR marks the start of such an outage, also when the failed call only read, and the next
/// call that commits a write (CommittedWrites) logs one INFO for its end. A call that only reads ends
/// nothing. A batch whose commit outcome is unknown (FaultStorage::CommitInDoubtException) is never
/// sent again: each of its reports answers false, and the core decides it later. A batch that the
/// storage refuses for another reason is written report by report, and only the refused ones answer
/// false.
///
/// Answers wait until the caller takes them with take_answers() and runs them on its own thread.
/// AuditFailClosedError ends the process.
class ReportWriter {
 public:
  /// Starts the writer thread.
  ReportWriter(FaultManagerCore & core, ReportWriterConfig config, LogSink & log);
  ReportWriter(const ReportWriter &) = delete;
  ReportWriter & operator=(const ReportWriter &) = delete;
  ReportWriter(ReportWriter &&) = delete;
  ReportWriter & operator=(ReportWriter &&) = delete;
  /// Calls stop().
  ~ReportWriter();

  enum class Submit {
    kQueued,
    /// A resend: @p done replaced the answer of the earlier request.
    kMerged,
    /// max_waiting_reports distinct reports wait already.
    kFull,
    /// stop() was called and the report merges into no job.
    kStopping,
  };

  /// Queues a report that FaultManagerCore::validate accepted, from @p client (an opaque key) at
  /// @p received_ns. A resend merges also after stop(). On kFull and kStopping @p done is never called.
  Submit submit_report(const fd::FaultReport & valid_report, const std::string & client, int64_t received_ns,
                       ReportDone done);

  /// Queues a ClearFault of @p code and @p source_id, as FaultManagerCore::clear takes them. When its time is
  /// up before its first attempt, or the storage stays unavailable for clear_timeout_sec after this call,
  /// @p done gets success=false and the clear is not applied.
  void submit_clear(const std::string & code, const std::string & source_id, bool skip_correlation_auto_clear,
                    ClearDone done);

  /// Queues a FaultManagerCore::tick behind every job queued before it. A waiting tick is dropped.
  void submit_tick(int64_t wall_now_ns);

  /// Moves out the answers that wait. The caller runs each one, then calls answers_sent(). A report
  /// answered this way no longer takes resends.
  std::vector<std::function<void()>> take_answers();

  /// The caller has run @p count answers it took.
  void answers_sent(size_t count);

  /// True from the arrival of a report into the record @p id until its answer is taken (queued, being written or
  /// waiting for a retry, answered), and from the arrival of a clear of its code until it is answered: a clear
  /// names its record only when it runs.
  bool has_job(const FaultId & id) const;

  /// Finishes the write in progress, then ends the thread. Its answers stay for take_answers(). A batch
  /// that waits for a retry and every queued job get no callback.
  void stop();

  /// Waits until every answer is taken and sent, at most @p timeout. True when none is left.
  bool wait_answers_sent(std::chrono::milliseconds timeout);

  /// Distinct reports that wait for a write, the batch in progress included.
  size_t waiting_reports() const;

 private:
  using Clock = std::chrono::steady_clock;

  struct ReportJob {
    fd::FaultReport report;
    /// The record the report goes into (FaultManagerCore::record_id_for).
    FaultId id;
    std::string client;
    int64_t received_ns{0};
    /// Answer of the client's newest request.
    ReportDone done;
    bool finished{false};
    bool accepted{false};
    /// A ClearFault of the code arrived after this report: a resend is a new event.
    bool cleared_after{false};
  };
  struct ClearJob {
    std::string code;
    std::string source_id;
    bool skip_correlation_auto_clear{false};
    ClearDone done;
    Clock::time_point deadline;
  };
  struct TickJob {
    int64_t wall_now_ns{0};
  };
  using Job = std::variant<ReportJob, ClearJob, TickJob>;

  void run();
  /// Writes in_flight_ until each job is answered or stop() is called. Caller holds @p lock.
  void write_reports(std::unique_lock<std::mutex> & lock);
  /// Runs @p job until it commits, is refused or times out. Caller holds @p lock.
  void write_clear(ClearJob & job, std::unique_lock<std::mutex> & lock);
  /// Caller holds @p lock.
  void write_tick(int64_t wall_now_ns, std::unique_lock<std::mutex> & lock);

  /// The answer slot of the report that @p report into the record @p id of @p client merges into, or null.
  /// Caller holds mutex_.
  ReportDone * merge_slot(const fd::FaultReport & report, const FaultId & id, const std::string & client);
  /// The newest report of @p client into the record @p id whose answer is not yet taken, or null. Caller holds
  /// mutex_.
  ReportJob * newest_report(const FaultId & id, const std::string & client);
  /// Moves in_flight_[i] for each of @p indexes to the answers with @p accepted. Caller holds @p lock.
  void finish_reports(const std::vector<size_t> & indexes, bool accepted, std::unique_lock<std::mutex> & lock);
  /// Queues the answer of a clear. Caller holds @p lock.
  void answer_clear(ClearDone done, const ClearOutcome & outcome, std::unique_lock<std::mutex> & lock);
  /// Calls config_.wake without the lock. Caller holds @p lock.
  void wake(std::unique_lock<std::mutex> & lock);
  /// Waits @p backoff, answering the queued clears whose time is up. False when stop() was called.
  bool wait_retry(Clock::duration backoff, std::unique_lock<std::mutex> & lock);
  /// Answers and drops the queued clears whose time is up. @p unavailable names the storage as the
  /// reason, else the writes ahead of them. Caller holds @p lock.
  void expire_clears(bool unavailable, std::unique_lock<std::mutex> & lock);
  /// Answers a clear whose time is up as not applied, with no storage call. Caller holds @p lock.
  void answer_expired_clear(ClearJob job, bool unavailable, std::unique_lock<std::mutex> & lock);
  void note_unavailable(const std::string & error);
  void note_written();

  FaultManagerCore & core_;
  ReportWriterConfig config_;
  LogSink & log_;
  /// Logger of the writer's DEBUG lines.
  std::string debug_logger_;

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::condition_variable answers_sent_cv_;
  std::deque<Job> pending_;
  /// The batch being written. Jobs stay here until the batch is done; a finished one has no answer slot.
  std::vector<ReportJob> in_flight_;
  /// Written reports whose answers wait for take_answers().
  std::vector<ReportJob> answered_reports_;
  std::vector<std::function<void()>> answered_clears_;
  /// The code of the clear being written, also while it waits for a retry.
  std::optional<std::string> writing_clear_;
  /// Answers taken and not yet sent.
  size_t answers_out_{0};
  size_t waiting_reports_{0};
  bool stopping_{false};
  /// A storage call failed as unavailable, and no write committed since.
  bool outage_{false};
  std::string last_error_;
  std::thread thread_;
};

}  // namespace ros2_medkit_fault_manager::core
