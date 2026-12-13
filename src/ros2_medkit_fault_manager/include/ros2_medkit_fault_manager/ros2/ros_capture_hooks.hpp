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
  using CaptureFn = std::function<core::CaptureResult(const std::string &, uint8_t)>;
  using SeverityFn = std::function<void(const std::string &, uint8_t)>;
  using CodeFn = std::function<void(const std::string &)>;
  using ConfirmedFn = std::function<void(const std::string &, std::chrono::steady_clock::time_point)>;
  using ClearedLateFn =
      std::function<void(const std::string &, const std::vector<std::string> &, std::chrono::steady_clock::time_point)>;
  using HealFn = std::function<bool(const std::string &)>;

  RosCaptureHooks(CaptureFn capture_now, CodeFn on_prefailed, CodeFn on_cleared, ConfirmedFn on_confirmed,
                  CodeFn on_confirm_candidate, ClearedLateFn on_cleared_late, HealFn on_healed,
                  SeverityFn on_severity_changed)
    : capture_now_(std::move(capture_now))
    , on_prefailed_(std::move(on_prefailed))
    , on_cleared_(std::move(on_cleared))
    , on_confirmed_(std::move(on_confirmed))
    , on_confirm_candidate_(std::move(on_confirm_candidate))
    , on_cleared_late_(std::move(on_cleared_late))
    , on_healed_(std::move(on_healed))
    , on_severity_changed_(std::move(on_severity_changed)) {
  }

  core::CaptureResult capture_now(const std::string & code, uint8_t severity) override {
    return capture_now_(code, severity);
  }
  void on_severity_changed(const std::string & code, uint8_t severity) override {
    on_severity_changed_(code, severity);
  }
  void on_prefailed(const std::string & code) override {
    on_prefailed_(code);
  }
  void on_cleared(const std::string & code) override {
    on_cleared_(code);
  }
  void on_confirmed(const std::string & code, std::chrono::steady_clock::time_point committed_at) override {
    on_confirmed_(code, committed_at);
  }
  void on_confirm_candidate(const std::string & code) override {
    on_confirm_candidate_(code);
  }
  void on_cleared_late(const std::string & code, const std::vector<std::string> & auto_cleared_codes,
                       std::chrono::steady_clock::time_point cleared_at) override {
    on_cleared_late_(code, auto_cleared_codes, cleared_at);
  }
  bool on_healed(const std::string & code) override {
    return on_healed_(code);
  }

 private:
  CaptureFn capture_now_;
  CodeFn on_prefailed_;
  CodeFn on_cleared_;
  ConfirmedFn on_confirmed_;
  CodeFn on_confirm_candidate_;
  ClearedLateFn on_cleared_late_;
  HealFn on_healed_;
  SeverityFn on_severity_changed_;
};

}  // namespace ros2_medkit_fault_manager::ros2
