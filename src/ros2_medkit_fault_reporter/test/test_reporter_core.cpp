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

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "ros2_medkit_fault_reporter/core/reporter_core.hpp"

namespace fd = ros2_medkit::fault_detection;
using ros2_medkit_fault_reporter::FilterConfig;
using ros2_medkit_fault_reporter::core::ReporterCore;

namespace {

struct Sink {
  std::vector<fd::FaultReport> reports;
  size_t passed() const {
    size_t n = 0;
    for (const auto & r : reports) {
      n += r.kind == fd::ReportKind::kPassed ? 1 : 0;
    }
    return n;
  }
};

FilterConfig filter_with_threshold(int threshold) {
  FilterConfig config;
  config.enabled = true;
  config.default_threshold = threshold;
  config.default_window_sec = 10.0;
  return config;
}

}  // namespace

TEST(ReporterCore, PassedUnfilteredSendsExactlyOnePassedEachTime) {
  Sink sink;
  ReporterCore core("/x", filter_with_threshold(3), [&sink](const fd::FaultReport & r) {
    sink.reports.push_back(r);
    return true;
  });
  // Two heals of one code inside the filter window: one PASSED each. The
  // filtered path would forward every call of the second batch, because its
  // count stays at the threshold after the first forward.
  EXPECT_TRUE(core.report_passed_unfiltered("LOG_X_aaaa1111"));
  EXPECT_EQ(sink.passed(), 1u);
  EXPECT_TRUE(core.report_passed_unfiltered("LOG_X_aaaa1111"));
  EXPECT_EQ(sink.passed(), 2u);
  EXPECT_EQ(sink.reports.back().fault_code, "LOG_X_aaaa1111");
  EXPECT_EQ(sink.reports.back().source_id, "/x");
  EXPECT_FALSE(core.report_passed_unfiltered(""));
  EXPECT_EQ(sink.passed(), 2u);
}

TEST(ReporterCore, PassedUnfilteredClearsTheFilterCounts) {
  Sink sink;
  ReporterCore core("/x", filter_with_threshold(3), [&sink](const fd::FaultReport & r) {
    sink.reports.push_back(r);
    return true;
  });
  const uint8_t warn = 1;
  // Two FAILED held back (threshold 3), then the code heals.
  EXPECT_FALSE(core.report("LOG_X_aaaa1111", warn, "w"));
  EXPECT_FALSE(core.report("LOG_X_aaaa1111", warn, "w"));
  core.report_passed_unfiltered("LOG_X_aaaa1111");
  // A WARN that comes back is counted from zero: the third overall is held.
  EXPECT_FALSE(core.report("LOG_X_aaaa1111", warn, "w"));
  EXPECT_FALSE(core.report("LOG_X_aaaa1111", warn, "w"));
  EXPECT_TRUE(core.report("LOG_X_aaaa1111", warn, "w"));
  // PASSED counts were cleared too: one filtered PASSED is held again.
  core.report_passed_unfiltered("LOG_X_aaaa1111");
  const size_t before = sink.passed();
  EXPECT_FALSE(core.report_passed("LOG_X_aaaa1111"));
  EXPECT_EQ(sink.passed(), before);
}
