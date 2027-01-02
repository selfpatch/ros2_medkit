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
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"

namespace ros2_medkit_fault_manager::ros2 {

/// Runs the node's snapshot and rosbag capture for the core's capture calls. Each call forwards to
/// the function given at construction; the node reads its capture members when it runs.
class RosCaptureHooks : public core::CaptureHooks {
 public:
  using CaptureFn = std::function<core::CaptureResult(const FaultId &, uint8_t)>;
  using SeverityFn = std::function<void(const FaultId &, uint8_t)>;
  using RecordFn = std::function<void(const FaultId &)>;
  using ConfirmedFn = std::function<void(const FaultId &, std::chrono::steady_clock::time_point)>;
  using ClearCommittedFn =
      std::function<void(const FaultId &, const std::vector<FaultId> &, std::chrono::steady_clock::time_point)>;
  using HealFn = std::function<bool(const FaultId &, uint8_t)>;

  RosCaptureHooks(CaptureFn capture_now, RecordFn on_prefailed, SeverityFn on_cleared, ConfirmedFn on_confirmed,
                  RecordFn on_confirm_candidate, ClearCommittedFn on_clear_committed, HealFn on_healed,
                  SeverityFn on_severity_changed)
    : capture_now_(std::move(capture_now))
    , on_prefailed_(std::move(on_prefailed))
    , on_cleared_(std::move(on_cleared))
    , on_confirmed_(std::move(on_confirmed))
    , on_confirm_candidate_(std::move(on_confirm_candidate))
    , on_clear_committed_(std::move(on_clear_committed))
    , on_healed_(std::move(on_healed))
    , on_severity_changed_(std::move(on_severity_changed)) {
  }

  core::CaptureResult capture_now(const FaultId & id, uint8_t severity) override {
    return capture_now_(id, severity);
  }
  void on_severity_changed(const FaultId & id, uint8_t severity) override {
    on_severity_changed_(id, severity);
  }
  void on_prefailed(const FaultId & id) override {
    on_prefailed_(id);
  }
  void on_cleared(const FaultId & id, uint8_t severity) override {
    on_cleared_(id, severity);
  }
  void on_confirmed(const FaultId & id, std::chrono::steady_clock::time_point committed_at) override {
    on_confirmed_(id, committed_at);
  }
  void on_confirm_candidate(const FaultId & id) override {
    on_confirm_candidate_(id);
  }
  void on_clear_committed(const FaultId & id, const std::vector<FaultId> & auto_cleared,
                          std::chrono::steady_clock::time_point cleared_at) override {
    on_clear_committed_(id, auto_cleared, cleared_at);
  }
  bool on_healed(const FaultId & id, uint8_t severity) override {
    return on_healed_(id, severity);
  }

 private:
  CaptureFn capture_now_;
  RecordFn on_prefailed_;
  SeverityFn on_cleared_;
  ConfirmedFn on_confirmed_;
  RecordFn on_confirm_candidate_;
  ClearCommittedFn on_clear_committed_;
  HealFn on_healed_;
  SeverityFn on_severity_changed_;
};

}  // namespace ros2_medkit_fault_manager::ros2
