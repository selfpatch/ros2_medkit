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

#include <set>
#include <string>

#include "ros2_medkit_fault_manager/core/capture_groups.hpp"

using ros2_medkit_fault_manager::core::CaptureGroups;
using Admission = CaptureGroups::Admission;
using Start = CaptureGroups::Start;
using Owners = std::set<std::string>;

namespace {

/// Drive the sampling job of @p sampler to the end, the way SnapshotCapture::capture() does, and
/// return every record it wrote.
Owners write_all(CaptureGroups & groups, const std::string & code, const std::string & sampler) {
  Owners written;
  for (auto todo = groups.take_unwritten(code, sampler, written); !todo.empty();
       todo = groups.take_unwritten(code, sampler, written)) {
    written.insert(todo.begin(), todo.end());
  }
  return written;
}

}  // namespace

TEST(CaptureGroupsTest, RecordsConfirmingWhileTheCaptureIsQueuedShareIt) {
  CaptureGroups groups;
  EXPECT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  EXPECT_EQ(groups.start("F", "/a"), Start::kSample);
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a", "/b"}));
  EXPECT_FALSE(groups.has_group("F"));
}

TEST(CaptureGroupsTest, ARecordConfirmingWhileTheCaptureRunsIsWrittenByIt) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a", "/b"}));
}

TEST(CaptureGroupsTest, ARecordJoiningWhileTheSamplerWritesIsStillWritten) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  Owners written;
  auto todo = groups.take_unwritten("F", "/a", written);
  ASSERT_EQ(todo, (Owners{"/a"}));
  written.insert(todo.begin(), todo.end());
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  EXPECT_EQ(groups.take_unwritten("F", "/a", written), (Owners{"/b"}));
}

TEST(CaptureGroupsTest, ARecordConfirmingAfterTheCaptureWasWrittenGetsANewOne) {
  // Sharing a finished capture would hand the record a sample taken before it confirmed.
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  ASSERT_EQ(write_all(groups, "F", "/a"), (Owners{"/a"}));
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
  EXPECT_EQ(groups.start("F", "/b"), Start::kSample);
  EXPECT_EQ(write_all(groups, "F", "/b"), (Owners{"/b"}));
}

TEST(CaptureGroupsTest, AMemberConfirmingAgainWhileItRunsLeavesTheGroupAndGetsItsOwn) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  // /b is cleared and fails again while the shared capture runs. The running sample predates the
  // clear, so it is not written for /b.
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a"}));
  // The job queued for the new occurrence samples for /b alone, although the group closed.
  EXPECT_EQ(groups.start("F", "/b"), Start::kAlone);
  EXPECT_FALSE(groups.has_group("F"));
}

TEST(CaptureGroupsTest, AConfirmationWhileQueuedNeedsNoSecondJob) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  EXPECT_EQ(groups.admit("F", "/a"), Admission::kJoined);
}

TEST(CaptureGroupsTest, AJobOfAMemberOfARunningGroupDoesNothing) {
  CaptureGroups groups;
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  EXPECT_EQ(groups.start("F", "/b"), Start::kShared);
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a", "/b"}));
}

TEST(CaptureGroupsTest, AnEvictedQueuedJobDropsTheGroupForEveryMember) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  groups.withdraw("F", "/a");
  EXPECT_FALSE(groups.has_group("F"));
  // The next confirmation opens a new group instead of joining a capture that never runs.
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
}

TEST(CaptureGroupsTest, OnlyThePrimaryOfAQueuedGroupCanWithdrawIt) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  groups.withdraw("F", "/b");
  EXPECT_TRUE(groups.has_group("F"));
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  groups.withdraw("F", "/a");  // too late: the job already runs
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a", "/b"}));
}

TEST(CaptureGroupsTest, AWithdrawnSoloJobLeavesTheGroupAlone) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  groups.withdraw("F", "/a");
  EXPECT_TRUE(groups.has_group("F"));
  // /a left the group when it confirmed again, and its own job is gone: the sampler writes nobody.
  EXPECT_TRUE(write_all(groups, "F", "/a").empty());
  EXPECT_FALSE(groups.has_group("F"));
  // The solo claim went with the withdrawn job: a later job of /a samples for a group again.
  EXPECT_EQ(groups.start("F", "/a"), Start::kSample);
}

TEST(CaptureGroupsTest, AFailedCaptureDropsTheGroup) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  groups.drop("F");
  EXPECT_FALSE(groups.has_group("F"));
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
}

TEST(CaptureGroupsTest, CodesAreGroupedApart) {
  CaptureGroups groups;
  EXPECT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  EXPECT_EQ(groups.admit("G", "/b"), Admission::kEnqueue);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a"}));
  EXPECT_TRUE(groups.has_group("G"));
}

TEST(CaptureGroupsTest, ASamplerWhoseGroupIsGoneWritesItsOwnRecordOnly) {
  CaptureGroups groups;
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  groups.drop("F");
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a"}));
}

TEST(CaptureGroupsTest, AMemberConfirmingTwiceWhileItRunsNeverGetsTheRunningSample) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  // /b is cleared and confirmed twice while the capture runs. Both occurrences are newer than
  // the running sample, so each gets a job of its own and the run writes /a only.
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
  EXPECT_FALSE(groups.still_member("F", "/b"));
  EXPECT_EQ(write_all(groups, "F", "/a"), (Owners{"/a"}));
  EXPECT_EQ(groups.start("F", "/b"), Start::kAlone);
  EXPECT_EQ(groups.start("F", "/b"), Start::kAlone);
}

TEST(CaptureGroupsTest, AMemberThatLeavesWhileTheSamplerWritesIsSkipped) {
  CaptureGroups groups;
  ASSERT_EQ(groups.admit("F", "/a"), Admission::kEnqueue);
  ASSERT_EQ(groups.admit("F", "/b"), Admission::kJoined);
  ASSERT_EQ(groups.start("F", "/a"), Start::kSample);
  const auto todo = groups.take_unwritten("F", "/a", {});
  ASSERT_EQ(todo, (Owners{"/a", "/b"}));
  // While /a is written, /b is cleared and confirmed again: the copy still names it.
  EXPECT_TRUE(groups.still_member("F", "/b"));
  EXPECT_EQ(groups.admit("F", "/b"), Admission::kEnqueue);
  EXPECT_FALSE(groups.still_member("F", "/b"));
  EXPECT_TRUE(groups.still_member("F", "/a"));
}
